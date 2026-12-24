"""ml/ 에서, libs/srf-gym/.venv 의 파이썬으로: python -m unittest rl_nav.test_env   (world/out 이 있어야 한다)"""
import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch
from srf_gym.export import export
from srf_gym.registry import Task
from srf_gym.train import Trainer

from .env import inside

TASK = Task("rl_nav")
CFG, AGENT = TASK.cfgs()


def make(num_envs, device="cpu", play=True, **collision_monitor):
    cfg, _ = TASK.cfgs(play=play)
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
        self.assertAlmostEqual(env.command.blocked.float().mean().item(), 0.14, delta=0.03)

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

    def test_policy_folder(self):
        """견본의 원본값만으로 관측이 다시 나온다. 목록은 한 줄이다 (srf_engine 의 yaml 은 줄이 바뀐 [ ] 를 못 읽는다)."""
        env = eval_env()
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
