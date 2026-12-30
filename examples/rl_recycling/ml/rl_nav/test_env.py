"""ml/ 에서, libs/srf-gym/.venv 의 파이썬으로: python -m unittest rl_nav.test_env   (world/out 이 있어야 한다)"""
import json
import math
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np
import torch
from robot_cfg import FLOOR_FRICTION, WHEEL_FRICTION
from srf_gym.configclass import to_yaml
from srf_gym.export import export
from srf_gym.footprint import corners, footprint
from srf_gym.registry import Task
from srf_gym.train import Trainer

from .command import RlNavCommand
from .env import inside
from .env_cfg import RandomizeCfg, measured
from .evaluate import pursuit
from .planner import LETHAL

TASK = Task("rl_nav")
CFG, AGENT = TASK.cfgs()


def make(num_envs, device="cpu", play=True, replan=False, **collision_monitor):
    cfg, _ = TASK.cfgs(play=play)
    cfg.replan.enabled = replan
    cfg.scene.num_envs, cfg.device = num_envs, device
    for name, value in collision_monitor.items():
        setattr(cfg.collision_monitor, name, value)
    return TASK.env(cfg)


def eval_env(device="cpu"):
    return make(4, device)


def observe(raw):
    """samples.json 의 원본값만 보고 env.py 맨 위 설명대로 다시 만든 관측 (C++ 이 할 일). 환경 코드를 쓰지 않는다."""
    x, y, yaw = raw["pose"]
    def local(p):
        dx, dy = p[0] - x, p[1] - y
        return [math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy]
    way, points, start, k = raw["path"], [], 0.0, 0
    length = sum(math.dist(a, b) for a, b in zip(way, way[1:]))
    for a, b in zip(way, way[1:]):
        step = math.dist(a, b)
        while k * 0.05 < length - 0.025 and k * 0.05 <= start + step:
            t = (k * 0.05 - start) / step
            points.append([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])])
            k += 1
        start += step
    points.append(way[-1])
    nearest = min(range(len(points)), key=lambda i: math.dist(points[i], (x, y)))
    path = [v for n in range(6, 31, 6) for v in local(points[min(nearest + n, len(points) - 1)])]
    scan = [3.5 if r is None or r < 0.12 else r for r in raw["scan"]]
    gx, gy = local(raw["goal"])
    turn = raw["goal"][2] - yaw
    return [*path, *(min(3.5, *scan[i : i + 10]) for i in range(0, 360, 10)), *raw["odom"], raw["imu"], *raw["previous_actions"][0], *raw["previous_actions"][1],
            math.hypot(gx, gy), gy / math.hypot(gx, gy), gx / math.hypot(gx, gy), math.sin(turn), math.cos(turn), float(raw["holding"])]


class NavEnvTest(unittest.TestCase):
    def test_same_seed_same_result(self):
        def roll():
            env, raw = make(4, play=False), torch.Generator().manual_seed(3)
            env.steps[:] = 0
            out = [*env.reset().values()]
            for _ in range(20):
                obs, reward, *_ = env.step(torch.randn(4, 2, generator=raw))
                out += [*obs.values(), reward]
            return out
        self.assertTrue(all(torch.equal(a, b) for a, b in zip(roll(), roll())))

    def test_first_observation_after_a_reset_is_of_the_new_scene(self):
        env = eval_env()
        env.reset()
        env.steps[:] = env.max_steps - 1
        env.step(torch.ones(4, 2))  # 시간 초과 → 새 판
        self.assertTrue(torch.allclose(env.position, env.command.start[env.scene, :2], atol=1e-5))
        self.assertTrue((env.steps == 0).all() and (env.action == 0).all() and (env.advance == 0).all())
        self.assertFalse(env.hit.any())

    def test_reward_terms(self):
        """항마다 이름 · 무게가 제자리에 있고, 부호가 뜻대로다."""
        env = make(1)
        env.reset()
        env.step(torch.zeros(1, 2))
        env.action, env.previous = torch.zeros(1, 2), torch.zeros(1, 2)
        env.advance, env.off_path, env.clearance, env.arrived = torch.tensor([0.02]), torch.tensor([0.0]), torch.tensor([1.0]), torch.tensor([False])
        def now():
            env.rewards(env)
            return {name: round(float(value), 4) for name, value in env.rewards.last.items()}
        self.assertEqual(now(), {"progress": 0.2, "off_path": 0.0, "near": 0.0, "contact": 0.0, "action_change": 0.0, "arrive": 0.0})
        env.off_path, env.clearance, env.arrived, env.action = torch.tensor([0.5]), torch.tensor([0.04]), torch.tensor([True]), torch.tensor([[0.0, 1.0]])
        self.assertEqual(now(), {"progress": 0.2, "off_path": -0.05, "near": -0.1, "contact": 0.0, "action_change": -0.05, "arrive": 20.0})
        env.contact.touched[:] = True  # 닿으면서 도착한 것은 도착이 아니다
        self.assertEqual([now()[name] for name in ("contact", "arrive")], [-20.0, 0.0])

    def test_the_body_holds_every_collision_shape(self):
        """설정의 몸 = 모델의 몸 = 계획기의 몸. 바퀴 하나라도 밖에 있으면 틀린다."""
        env = make(1)
        m, d, body = env.world.model, mujoco.MjData(env.world.model), np.array(CFG.robot.footprint)
        qpos = env.qpos0.numpy().astype(float)
        model = footprint(m, "base_footprint", qpos)
        self.assertTrue(len(model) == len(body) and all(np.abs(model - p).max(1).min() < 5e-4 for p in body), f"모델의 몸: {model.round(4).tolist()}")
        edge = np.roll(body, -1, 0) - body
        outward = np.stack([edge[:, 1], -edge[:, 0]], 1) / np.linalg.norm(edge, axis=1)[:, None]
        out = lambda points: ((points[:, None] - body) * outward).sum(2).max(1)  # 양수면 밖으로 나온 거리
        root = m.body("base_footprint").id
        for grip in (m.jnt_range[m.joint("gripper_left_joint").id]):  # 집게를 닫아도 열어도
            d.qpos[:] = qpos
            for name in ("gripper_left_joint", "gripper_right_joint"):
                d.qpos[m.joint(name).qposadr[0]] = grip
            mujoco.mj_kinematics(m, d)
            checked = 0
            for g in range(m.ngeom):
                if m.body_rootid[m.geom_bodyid[g]] == root and m.geom_contype[g]:
                    points = ((corners(m, d, g) - d.xpos[root]) @ d.xmat[root].reshape(3, 3))[:, :2]
                    self.assertLess(out(points).max(), 1e-3, m.body(m.geom_bodyid[g]).name)
                    checked += 1
            self.assertGreater(checked, 15)
        planner, holding = (np.array(json.loads(line)) for line in (env.folder / CFG.scene.path / "footprint.txt").read_text().splitlines())
        self.assertTrue(np.allclose(holding[holding[:, 0] > 0.1], [[CFG.robot.held[0], -CFG.robot.held[1]], CFG.robot.held], atol=1e-4))
        self.assertLess(out(planner).max(), 0.003)  # 앱은 메시를 외곽 상자로 놓아 뒤로 2 mm 크다
        self.assertAlmostEqual(np.abs(planner[:, 1]).max(), body[:, 1].max(), delta=5e-4)
        front, side, c = body[:, 0].max(), body[:, 1].max(), CFG.collision_monitor
        self.assertAlmostEqual(c.rotation_clearance, np.linalg.norm(body, axis=1).max() + 0.01, delta=5e-4)
        self.assertTrue(np.allclose(c.stop + c.slow, [front + 0.06, side + 0.01, front + 0.20, side + 0.04]))  # engine.cpp 의 다각형

    def test_monitor_reaches_further_while_holding(self):
        """몸 가운데에서 20 cm 앞의 물체: 빈 손은 감속만 (정지 0.1455), 물건을 들면 선다 (0.227). 앱과 같은 값."""
        env = make(2)
        env.held[:] = torch.tensor([[0.0], [1.0]])
        ahead = torch.full((2, env.beams.shape[0]), math.inf)
        ahead[:, :10] = 0.20 - env.scan_x
        env.lidar.read = lambda: ahead
        env._sense()
        self.assertEqual(env.in_stop.tolist(), [False, True])
        self.assertEqual(env.in_slow.tolist(), [True, True])
        c, robot = CFG.collision_monitor, CFG.robot
        self.assertTrue(np.allclose([c.stop[0] + env.reach, c.slow[0] + env.reach], [robot.held[0] + 0.06, robot.held[0] + 0.20], atol=1e-4))

    def test_clearance_is_to_the_true_shapes(self):
        """틈이 0 이 되는 자리와 물리가 닿는 자리가 같다. 라이다가 못 보는 통 앞턱 (높이 2.5 cm) 도 센다."""
        env = make(1)
        front, side = env.bodies[0, :, 0].max().item(), env.bodies[0, :, 1].max().item()
        away = torch.tensor([[[9.0, 9.0, 0.0]] * 3])
        gap = lambda x, y, yaw, boxes=away, holding=False: env.gaps(torch.tensor([[x, y, yaw]]), boxes, torch.tensor([holding])).item()
        self.assertAlmostEqual(gap(2.1025 - front - 0.05, 0.5, 0.0), 0.05, delta=1e-3)  # 통 앞턱 (앞면 x 2.1025) 앞 5 cm
        self.assertAlmostEqual(gap(1.0, 0.056 + side + 0.03, 0.0), 0.03, delta=1e-3)    # 바퀴에서 벽 (안쪽 면 y 0.056) 까지 3 cm
        self.assertEqual(gap(1.0, 0.056 + side - 0.01, 0.0), 0.0)
        self.assertAlmostEqual(gap(1.2, 1.0, 0.0, torch.tensor([[[1.2 + front + 0.02 + 0.035, 1.0, math.pi / 2], [9.0, 9.0, 0.0], [9.0, 9.0, 0.0]]])), 0.02, delta=1e-3)
        held = CFG.robot.held[0]
        self.assertAlmostEqual(gap(2.1025 - held - 0.05, 0.5, 0.0, holding=True), 0.05, delta=1e-3)  # 물건을 들면 앞이 0.167
        self.assertEqual(gap(2.1025 - held + 0.01, 0.5, 0.0, holding=True), 0.0)
        for holding in (False, True):  # 물건이 겹치면 든 판만 닿은 것이다
            env.reset()
            env.held[:] = float(holding)
            qpos = env.world.qpos.clone()
            qpos[:, env.base_q : env.base_q + 2] = torch.tensor([2.1025 - held + 0.01, 0.5])
            qpos[:, env.base_q + 3 : env.base_q + 7] = torch.tensor([1.0, 0, 0, 0])
            env.world.set_state(torch.ones(1, dtype=torch.bool), qpos, torch.zeros_like(env.world.qvel))
            env.update()
            self.assertEqual(env.hit.item(), holding)
        for shift, touch in ((0.004, False), (-0.004, True)):  # 물리로도: 바퀴가 벽에 4 mm 앞 · 4 mm 안
            env.reset()
            qpos = env.world.qpos.clone()
            qpos[:, env.base_q : env.base_q + 2] = torch.tensor([1.0, 0.056 + side + shift])
            qpos[:, env.base_q + 3 : env.base_q + 7] = torch.tensor([1.0, 0, 0, 0])
            env.world.set_state(torch.ones(1, dtype=torch.bool), qpos, torch.zeros_like(env.world.qvel))
            env.world.step(1)
            self.assertEqual(env.contact.read().item(), touch)

    def test_play_is_a_copy(self):
        play = CFG.play()
        self.assertEqual((play.command.fixed, play.scene.num_envs, CFG.command.fixed, CFG.scene.num_envs), (True, 500, False, 1024))

    def test_share_of_hard_scenes(self):
        env = make(1000, play=False)
        env.reset()
        blocked, tight = env.command.blocked[env.scene], env.clearance < CFG.command.tight_start  # 놓인 자리에서 다시 잰 틈
        hard = CFG.command.blocked_scenes + CFG.command.tight_scenes
        self.assertAlmostEqual((blocked | tight).float().mean().item(), hard, delta=0.05)
        self.assertGreater(blocked.float().mean().item(), hard / 2 - 0.05)
        self.assertGreater(tight.float().mean().item(), hard / 2 - 0.05)
        self.assertAlmostEqual(env.command.blocked.float().mean().item(), 0.16, delta=0.03)

    def test_nobody_starts_touching(self):
        """시작 · 목표 자리에서 몸 (든 장면은 물건까지) 이 아무것에도 안 겹친다. 반은 들고 간다."""
        env = make(500)
        env.reset()
        self.assertFalse(env.hit.any())
        self.assertEqual(env.held.mean().item(), 0.5)
        self.assertGreater(env.gaps(env.command.goal, env.command.boxes, env.command.holding).min().item(), 0)

    def test_geometry(self):
        env = eval_env()
        env.reset()
        start, goal = env.command.start[env.scene], env.command.goal[env.scene]
        self.assertTrue(torch.allclose(env.goal_distance, (goal - start)[:, :2].norm(dim=1), atol=1e-4))
        # 로봇 앞을 보고 세우면 라이다 0 칸이 그 거리다: 넷째 벽 (y 0.05 의 안쪽 면 0.056) 을 본다
        qpos = env.world.qpos.clone()
        qpos[:, env.base_q : env.base_q + 2] = torch.tensor([0.45, 0.6])
        qpos[:, env.base_q + 3 : env.base_q + 7] = torch.tensor([math.cos(-math.pi / 4), 0, 0, math.sin(-math.pi / 4)])
        env.world.set_state(torch.ones(4, dtype=torch.bool), qpos, torch.zeros_like(env.world.qvel))
        env.update()
        self.assertTrue(torch.allclose(env.yaw, torch.full((4,), -math.pi / 2), atol=1e-5))
        self.assertTrue(torch.allclose(env.bins[:, 0], torch.full((4,), 0.6 - 0.056 + env.scan_x * -1), atol=0.05))

    def test_collision_monitor_matches_the_node(self):
        env = eval_env()
        env.reset()
        yes, no = torch.ones(4, dtype=torch.bool), torch.zeros(4, dtype=torch.bool)
        command = torch.tensor([[0.2, 0.5], [-0.05, 0.5], [0.0, 0.5], [0.0, 0.5]])
        env.nearest = torch.tensor([0.1, 0.1, 0.3, 0.1])
        env.in_stop, env.in_slow = no, no
        self.assertTrue(torch.equal(env.collision_monitor(command), command))
        env.in_slow = yes
        self.assertTrue(torch.allclose(env.collision_monitor(command), torch.tensor([[0.12, 0.3], [-0.03, 0.3], [0.0, 0.5], [0.0, 0.5]])))
        env.in_stop = yes  # 앞으로는 선다 · 뒤로는 천천히 · 제자리 회전은 둘레가 비었을 때만
        self.assertTrue(torch.allclose(env.collision_monitor(command), torch.tensor([[0.0, 0.0], [-0.015, 0.15], [0.0, 0.5], [0.0, 0.0]])))

    def test_turn_polygons_match_the_node(self):
        square = lambda y: [0.1, y, -0.2, y, -0.2, y + 0.1, 0.1, y + 0.1]
        limits = lambda v, w: dict(zip(("linear_min", "linear_max", "theta_min", "theta_max"), (*v, *w)))
        turn = [{"points": square(0.1), **limits((-0.06, 0.02), (0.01, 9.0))}, {"points": square(-0.2), **limits((-0.06, 0.02), (-9.0, -0.01))}]
        env = make(4, turn=turn)
        env.reset()
        no = torch.zeros(4, dtype=torch.bool)
        env.in_stop, env.in_slow, env.in_turn = no, no, torch.tensor([[True, False]] * 4)  # 왼쪽 다각형에만 점이 있다
        command = torch.tensor([[0.0, 0.5], [-0.05, -0.5], [-0.05, 0.5], [0.2, 0.5]])
        self.assertTrue(torch.equal(env.collision_monitor(command), torch.tensor([[0.0, 0.0], [-0.05, -0.5], [0.0, 0.0], [0.0, 0.0]])))  # 마지막: 맞는 다각형이 없으면 선다
        x, y = torch.tensor([[0.0, 0.0, 0.2]]), torch.tensor([[0.15, 0.05, 0.15]])
        self.assertEqual(inside(x, y, env.turn_shapes[0]).tolist(), [[True, False, False]])

    def test_driving(self):
        """앞으로 가라 하면 그 속도로 가고, 제자리로 돌라 하면 돈다. 흔들면 나아간 거리가 0 이다."""
        env = eval_env()
        env.reset()
        env.delay[:] = 0
        env.in_stop[:] = env.in_slow[:] = False
        env.collision_monitor = lambda command: command
        half = 0.155
        for _ in range(8):
            env.step(torch.tensor([[(0.1 - 0.105) / half, 0.0]] * 2 + [[-0.105 / half, 0.5]] * 2))
        self.assertTrue(torch.allclose(env.velocity[:2, 0], torch.full((2,), 0.1), atol=0.03))
        self.assertTrue(torch.allclose(env.velocity[2:, 1], torch.full((2,), 0.5), atol=0.1))
        self.assertTrue(torch.allclose(env.odom, env.velocity, atol=0.05))

    def test_delay_up_to_two_steps(self):
        """행동은 delay 틱 뒤에 닿는다: 한 걸음 (10 틱) 을 넘으면 그 앞의 행동이 아직 남아 있다."""
        env = make(3)
        env.reset()
        env.collision_monitor = lambda command: command
        env.cfg.velocity_smoother.max_linear_accel = 1e9
        env.delay[:] = torch.tensor([0, 7, 15])
        env.earlier[:], env.previous[:], env.action[:] = (torch.tensor([[v, 0.0]] * 3) for v in (0.05, 0.1, 0.2))
        got = []
        for tick in range(10):
            env.apply_action(tick)
            got.append(env.smoothed[:, 0].clone())
        for world, want in enumerate(([0.2] * 10, [0.1] * 7 + [0.2] * 3, [0.05] * 5 + [0.1] * 5)):
            self.assertTrue(np.allclose(torch.stack(got)[:, world], want), world)

    def test_planner_matches_the_app(self):
        """팽창한 비용은 칸마다, 길은 점마다 진짜 costmap · navfn 이 낸 것과 같다 (끼인 시작 · 막힌 목표 · 없는 길까지 300 개)."""
        env = make(1, replan=True)
        p, cells = env.planner, env.planner.width * env.planner.height
        rows = [np.array(line.split(), float) for line in (env.folder / CFG.scene.path / "plans.txt").read_text().splitlines()]
        costs = torch.tensor(np.stack([r[5 : 5 + cells] for r in rows])).long().view(-1, p.height, p.width)
        body, start, goal = torch.tensor([int(r[0]) for r in rows]), *(torch.tensor(np.stack([r[k : k + 2] for r in rows])) for k in (1, 3))
        self.assertTrue(torch.equal(p.costs(costs == LETHAL, body), costs))
        ways, last, found = p.plan(costs, start, goal)
        self.assertGreater(int(found.sum()), 200)
        self.assertGreater(int((~found).sum()), 20)
        for r, way, n, ok in zip(rows, ways, last, found):
            self.assertEqual(int(r[5 + cells]), int(n + 1) if ok else 0)
            if ok:
                self.assertTrue(np.allclose(way[: n + 1], r[6 + cells :].reshape(-1, 2), atol=1e-3))

    def test_measured_values(self):
        """fit.json 이 없으면 손으로 적은 범위 그대로, 있으면 잰 값 ± 2 sigma. 틀린 파일이면 멈춘다."""
        env = make(2)
        m = env.world.model
        self.assertEqual([float(m.geom_friction[g][0]) for g in env.wheel_geoms] + [float(m.geom("floor").friction[0])], [WHEEL_FRICTION, WHEEL_FRICTION, FLOOR_FRICTION])
        self.assertEqual(measured("", ""), RandomizeCfg())
        fit = {"wheel_left_ratio": (1.01, 0.01), "wheel_right_ratio": (0.98, 0.0), "floor_friction": (0.7, 0.1), "base_mass": (1.1, 0.05)}
        with tempfile.TemporaryDirectory() as folder:
            def save(fit, robot="a"):
                (Path(folder) / "fit.json").write_text(json.dumps({"robot": robot, "source": [], "fit": {k: {"value": v, "sigma": s, "seen": k == "floor_friction"} for k, (v, s) in fit.items()}}))
                return Path(folder) / "fit.json"
            cfg = measured("a", save(fit))
            # run 의 params 에 풀어낸 범위가 남으니, 다시 읽을 때 (채점 · 내보내기) 는 fit.json 이 없어도 같다
            task = Task("rl_nav")
            written, agent = task.cfgs()
            written.randomize = cfg
            (Path(folder) / "params").mkdir()
            for name, value in (("env", written), ("agent", agent)):
                (Path(folder) / "params" / f"{name}.yaml").write_text(to_yaml(value), encoding="utf-8")
            self.assertEqual(task.cfgs(checkpoint=f"{folder}/checkpoints/model_0.pt")[0], written)
            for ours, theirs in ((cfg.wheel_ratio[0], [0.99, 1.03]), (cfg.wheel_ratio[1], [0.98, 0.98]), (cfg.wheel_friction, [0.5, 0.9]), (cfg.body_mass, [1.0, 1.2])):
                self.assertTrue(np.allclose(ours, theirs))
            self.assertNotIn(folder, cfg.source)
            self.assertIn("base_mass (못 가려냄)", cfg.source)
            self.assertNotIn("floor_friction (", cfg.source)
            self.assertEqual(cfg.delay_ticks, RandomizeCfg().delay_ticks)
            with self.assertRaises(ValueError):
                measured("b", save(fit))
            with self.assertRaises(ValueError):
                measured("truth-101", save(fit, "truth-101"))
            with self.assertRaises(ValueError):
                measured("a", save({**fit, "floor_friction": (0.4, 0.1)}))
            with self.assertRaises(KeyError):
                measured("a", save({"base_mass": (1.0, 0.1)}))
            with self.assertRaises(FileNotFoundError):
                measured("a", Path(folder) / "none.json")
        # 비었으면 난수를 하나도 더 뽑지 않고 바퀴 명령에 꼭 1 을 곱한다: 배우는 값이 한 비트도 안 바뀐다
        draws, uniform = [], env.uniform
        env.uniform = lambda *a: (draws.append(a), uniform(*a))[1]
        env.reset()
        empty = len(draws)
        self.assertTrue((env.ratio == 1.0).all())
        env.cfg.randomize.wheel_ratio = [[0.9, 1.1], [1.8, 2.2]]
        env.reset()
        self.assertEqual(len(draws) - empty, empty + 1)
        self.assertTrue(torch.allclose(env.ratio[:, 1], env.ratio[:, 0] * 2) and env.ratio[0, 0] != env.ratio[1, 0])
        env.cfg.randomize.wheel_ratio = [[0.5, 0.5], [1.0, 1.0]]
        env.reset()
        self.assertEqual(env.ratio.tolist(), [[0.5, 1.0]] * 2)
        env.smoothed[:], env.action[:], env.delay[:] = torch.tensor([0.1, 0.0]), torch.tensor([0.1, 0.0]), 0
        env.collision_monitor = lambda command: command
        env.apply_action(0)
        wheel = env.world.ctrl[:, env.wheels]
        self.assertTrue(torch.allclose(wheel[:, 0], wheel[:, 1] / 2) and (wheel > 0).all())

    def test_replans_around_the_boxes_it_has_seen(self):
        """몸 앞 끝 (0.0855) 보다 상자가 가까운 길은 모두 다시 내고, 상자를 모르는 단순 추종도 돌아간다.
        상자가 0.0855–0.153 (반폭) 에 있는 길은 앱의 is_path_valid 처럼 막히지 않은 것으로 친다: 몸 옆은 걸리는데 길을 안 바꾼다."""
        def roll(replan):
            env = make(100, replan=replan)
            result = TASK.evaluation(env).rollout(pursuit(env))
            c = env.cfg
            near = RlNavCommand(c.command, c.randomize.load_ratio, env.folder / c.scene.path / c.command.scenes, c.path.spacing, c.robot.footprint[0][0], env.box, "cpu").blocked[env.scene]
            return env.command.blocked[env.scene], near, result
        blocked, near, old = roll(False)
        *_, new = roll(True)
        self.assertGreaterEqual(int(near.sum()), 5)
        self.assertEqual(float(old["replans"].sum()), 0)
        gone = near & (new["progress"] > 0.05)  # 벽에 붙어 출발해 정지 다각형에 걸린 채 한 발도 못 간 판은 상자를 볼 일이 없다
        self.assertGreaterEqual(int(gone.sum()), 5)
        self.assertTrue((new["replans"][gone] >= 1).all())
        self.assertLess(new["replans"][~blocked].mean().item(), 0.5)
        self.assertGreater(new["arrive"][near].mean().item(), old["arrive"][near].mean().item() + 0.3)

    def test_waiting_costs_nothing_and_ends(self):
        """길이 없으면 정책이 무엇을 내든 서 있고 보상은 0 이다. 길이 나면 1 s 안에 다시 간다."""
        env = make(4, replan=True)
        env.reset()
        plan, env.planner.plan = env.planner.plan, lambda costs, start, goal: (torch.zeros(len(costs), 2, 2), torch.ones(len(costs), dtype=torch.long), torch.zeros(len(costs), dtype=torch.bool))
        env.waiting[:] = True
        total = torch.zeros(4)
        for k in range(40):
            _, reward, *_ = env.step(torch.tensor([[1.0, -1.0 if k % 2 else 1.0]] * 4))
            total += reward
        self.assertTrue(env.waiting.all() and (env.replans <= 1).all())
        self.assertLess(total.abs().max().item(), 0.02)
        self.assertLess(env.velocity.abs().max().item(), 0.01)
        env.planner.plan = plan
        for _ in range(10):
            env.step(torch.zeros(4, 2))
        self.assertFalse(env.waiting.any())

    def test_policy_folder(self):
        """견본의 원본값만으로 관측이 다시 나온다 (다시 낸 길도). 목록은 한 줄이다 (srf_engine 의 yaml 은 줄이 바뀐 [ ] 를 못 읽는다)."""
        env = make(4, replan=True)
        with tempfile.TemporaryDirectory() as folder:
            export(Trainer(env, AGENT, folder).policy, env, TASK, 1, 0, folder)
            line = next(l for l in (Path(folder) / "policy.yaml").read_text().splitlines() if l.strip().startswith("mean:"))
            samples = json.loads((Path(folder) / "samples.json").read_text())
        self.assertEqual(len(samples), 12)
        self.assertTrue(any(any(s["raw"]["previous_actions"][1]) for s in samples) and any(None in s["raw"]["scan"] for s in samples))
        self.assertTrue(any(r is not None and r < 0.12 for s in samples for r in s["raw"]["scan"]))
        for sample in samples:
            self.assertTrue(np.allclose(observe(sample["raw"]), sample["observation"], atol=1e-4))
        self.assertEqual(line.count(","), 58)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA 없음")
    def test_cpu_and_warp_agree(self):
        def roll(device):
            env = eval_env(device)
            env.reset()
            env.collision_monitor = lambda command: command
            env.delay[:], env.pose_error[:] = 0, 0
            for name, value in env.default.items():
                env.world.field(name)[:] = value
            env.world.set_state(torch.ones(4, dtype=torch.bool, device=env.device), env.world.qpos.clone(), torch.zeros_like(env.world.qvel))
            for _ in range(8):
                env.step(torch.tensor([[0.2, 0.3]] * 4, device=env.device))
            return torch.cat([env.position, env.yaw[:, None], env.clearance[:, None]], 1).cpu()
        self.assertLess(float((roll("cpu") - roll("cuda:0")).abs().max()), 0.005)


if __name__ == "__main__":
    unittest.main()
