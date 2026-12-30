"""RlNavEnv — 계획기가 낸 길을 따라 목표까지, 길을 막은 상자는 돌아서. 관측 · 행동 · 종료 · 흔들기가 여기 있다 (보상 reward.py, 장면 command.py, 숫자 env_cfg.py).

정책이 보는 값 (C++ 이 똑같이 만들어야 한다):
  path             받은 길을 처음부터 0.05 m 마다 찍은 점으로 고친다 (꺾은선을 따라 잰 거리, 길이 − 0.025 m 앞까지, 그리고 끝점).
                   로봇에 가장 가까운 점의 번호 + 6 · 12 · 18 · 24 · 30 번째 점 다섯 (x, y). 넘으면 끝점. base_footprint 기준, x 앞 · y 왼쪽
  lidar            칸 i = base_scan 의 10i … 10i+9 도 (0 = 앞, 반시계) 줄들의 최솟값, 3.5 까지. 빈 줄 (inf) 과 0.12 m 보다 가까운 줄은 3.5 로 친다
                   (scan 의 range_min 을 쓰지 않는다: 시뮬은 0.12 지만 진짜 LDS-03 은 0.05 부터 보낸다)
  velocity · gyro  odom 의 v (m/s) · w (rad/s), imu 의 z (rad/s)
  previous_action  바로 앞 정책 출력 (v, w), 그 앞 출력 (v, w). 처음은 0
  goal · goal_yaw  목표까지 거리 (m) · 방향의 sin · cos, 도착 자세 차이의 sin · cos
  holding          팔이 물건을 들었으면 1
센서 원본값에서 관측까지의 견본은 정책 폴더의 samples.json (raw 아래가 그 원본값).
"""
import math
from pathlib import Path

import numpy as np
import torch
from robot_cfg import ARM, GRIPPER
from srf_gym.articulation import Articulation
from srf_gym.control import approach
from srf_gym.envs.base_env import BaseEnv
from srf_gym.footprint import convex_hull, gap, rectangle
from srf_gym.sensors import ContactSensor, RayCaster
from srf_gym.terms import ActionTerm, EventTerm, ObservationTerm, TerminationTerm

from .command import BOXES, RlNavCommand, rotate
from .planner import Planner, resample
from .reward import reward_terms

BEAMS, BINS = 360, 36
VARIED = ("body_mass", "geom_friction", "actuator_gainprm", "actuator_biasprm")


def wrap(angle):
    return torch.atan2(torch.sin(angle), torch.cos(angle))


def inside(x, y, shape):
    """점이 다각형 (꼭짓점, 2) 안인가 (홀짝)."""
    a, b = shape, shape.roll(-1, 0)
    x, y = x[..., None], y[..., None]
    crosses = (a[:, 1] > y) != (b[:, 1] > y)
    at = a[:, 0] + (y - a[:, 1]) * (b[:, 0] - a[:, 0]) / torch.where(a[:, 1] == b[:, 1], 1.0, b[:, 1] - a[:, 1])
    return (crosses & (x < at)).sum(-1) % 2 == 1


class RlNavEnv(BaseEnv):
    folder = Path(__file__).resolve().parent
    varied_fields = VARIED

    def __init__(self, cfg):
        super().__init__(cfg)
        world, m, n, device = self.world, self.world.model, self.num_envs, self.device
        # 몸 둘: 빈 손 · 물건을 든 때 (앞으로 나온 물건까지 감싼 것). 꼭짓점 수를 맞춰 세상마다 골라 쓴다
        front, side = cfg.robot.held
        bodies = [np.array(cfg.robot.footprint), convex_hull(np.array([*cfg.robot.footprint, [front, side], [front, -side]]))]
        for k in range(2):
            while len(bodies[k]) < max(map(len, bodies)):
                bodies[k] = np.append(bodies[k], [(bodies[k][-1] + bodies[k][0]) / 2], 0)
        self.bodies = torch.tensor(np.stack(bodies), dtype=torch.float, device=device)
        fixed = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_type[g] == 6 and m.geom_contype[g]]  # 벽 · 기둥 · 통 (모두 바닥에 선 상자)
        size, quat, at = (torch.tensor(v[fixed], dtype=torch.float, device=device) for v in (m.geom_size, m.geom_quat, m.geom_pos))
        self.walls = rotate(rectangle(size[:, :2]), 2 * torch.atan2(quat[:, 3], quat[:, 0])[:, None]) + at[:, None, :2]
        box = max((m.geom_size[g] for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == "solid_0" and m.geom_contype[g]), key=max)
        self.box = torch.tensor(box[:2], dtype=torch.float, device=device)
        self.command = RlNavCommand(cfg.command, cfg.randomize.load_ratio, self.folder / cfg.scene.path / cfg.command.scenes, cfg.path.spacing, float(self.bodies[0, :, 1].max()), self.box, device)
        if cfg.command.fixed and n > self.command.count:
            raise ValueError(f"장면 {self.command.count} 개로 세상 {n} 개를 채울 수 없다")
        self.robot = Articulation(m, "base_footprint")
        self.base_q, self.base_v = self.robot.root_q, self.robot.root_v
        self.box_q = self.robot.joint_q(*(f"solid_{k}_free" for k in range(BOXES)))
        self.wheel_v = self.robot.joint_v("wheel_left_joint", "wheel_right_joint")
        self.wheels = self.robot.actuators("wheel_left", "wheel_right")
        self.arm = dict(zip(self.robot.actuators(*ARM, *GRIPPER), self.robot.joint_q(*ARM, *(f"{name}_joint" for name in GRIPPER))))
        self.base_body, self.hand_body = m.body("base_link").id, m.body("link5").id
        self.wheel_geoms = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("wheel_")]
        robot = torch.tensor(m.geom_group == 1, device=device)
        floor = torch.tensor([m.geom(g).name == "floor" for g in range(m.ngeom)], device=device)
        self.contact = ContactSensor(world, robot, ~robot & ~floor)
        angle = torch.arange(BEAMS, device=device) * 2 * math.pi / BEAMS
        self.beams = torch.stack([torch.cos(angle), torch.sin(angle), torch.zeros_like(angle)], 1)
        self.lidar = RayCaster(world, m.body("base_scan").id, self.beams, (0, 2))
        degrees = torch.arange(BEAMS, device=device) * 360 / BEAMS
        self.blocked = (degrees >= cfg.scan.blocked_deg[0]) & (degrees <= cfg.scan.blocked_deg[1])
        self.scan_x = float(m.body("base_scan").pos[0])
        self.reach = float(self.bodies[1, :, 0].max() - self.bodies[0, :, 0].max())  # 든 물건이 몸 앞으로 나온 길이
        # 도는 쪽마다 다른 정지 다각형 (srf-nav 의 velocity_polygon). 적지 않으면 끔. 차례대로 보고 명령이 처음 들어맞는 것 하나만 쓴다
        turn = cfg.collision_monitor.turn
        self.turn_shapes = [torch.tensor(t["points"], device=device).reshape(-1, 2) for t in turn]
        self.turn_ranges = torch.tensor([[t[k] for k in ("linear_min", "linear_max", "theta_min", "theta_max")] for t in turn], device=device).reshape(-1, 4)
        self.default = {name: world.field(name)[0].clone() for name in VARIED}

        self.planner = None
        if cfg.replan.enabled:
            r = cfg.replan
            self.planner = Planner(self.folder / cfg.scene.path / "map.txt", self.bodies, r.inflation_radius, r.cost_scaling_factor, r.tolerance, device)
            self.replan_steps = round(r.replanning_period / self.dt)
            self.marks = torch.zeros(n, self.planner.height, self.planner.width, dtype=torch.bool, device=device)  # 라이다가 본 칸 (obstacle_layer)

        self.scene = torch.arange(n, device=device) % self.command.count
        # 지금 따라가는 길: 0.05 m 마다의 점 (path) · 계획기가 준 점 (way). waiting: 길이 없어 서 있다
        points = max(cfg.replan.max_points, self.command.path.shape[1]) if self.planner else self.command.path.shape[1]
        self.path, self.way = (torch.zeros(n, max(points, first.shape[1]) if self.planner else first.shape[1], 2, device=device) for first in (self.command.path, self.command.way))
        self.last, self.way_last, self.replans = (torch.zeros(n, dtype=torch.long, device=device) for _ in range(3))
        self.waiting = torch.zeros(n, dtype=torch.bool, device=device)
        zeros = lambda *shape, **kw: torch.zeros(n, *shape, device=device, **kw)
        self.smoothed, self.previous, self.earlier = zeros(2), zeros(2), zeros(2)  # velocity_smoother 의 지금 값 · 앞 걸음의 행동 · 그 앞의 것
        if not 0 <= cfg.randomize.delay_ticks[0] <= cfg.randomize.delay_ticks[1] <= 2 * cfg.ticks:
            raise ValueError(f"delay_ticks {cfg.randomize.delay_ticks}: 행동 두 걸음 (0–{2 * cfg.ticks} 틱) 까지만 늦출 수 있다")
        self.delay, self.held, self.pose_error, self.varied = zeros(dtype=torch.long), zeros(1), zeros(3), zeros(3)
        self.covered = zeros(1, dtype=torch.bool)
        self.ratio = torch.ones(n, 2, device=device)  # 명령한 바퀴 속도 대비 실제 (왼쪽, 오른쪽)
        self.progress, self.advance, self.passed = zeros(), zeros(), zeros()
        if not cfg.command.fixed:
            c = self.command
            c.weigh(torch.cat([self.gaps(c.start[i : i + 1000], c.boxes[i : i + 1000], c.holding[i : i + 1000]) for i in range(0, c.count, 1000)]))

        self.set_terms(
            actions=[ActionTerm("linear_velocity", "m/s", *cfg.action.linear), ActionTerm("angular_velocity", "rad/s", *cfg.action.angular)],
            observations={
                "policy": [  # 이름 · 차례 · 크기 · 단위 = examples/rl_recycling 의 nav_spec()
                    ObservationTerm("path", 2 * cfg.path.ahead_points, "m", lambda e: e.ahead.flatten(1)),
                    ObservationTerm("lidar", BINS, "m", lambda e: e.bins),
                    ObservationTerm("velocity", 2, "", lambda e: e.odom),
                    ObservationTerm("gyro", 1, "rad/s", lambda e: e.world.qvel[:, e.base_v + 5 : e.base_v + 6]),
                    ObservationTerm("previous_action", 4, "", lambda e: torch.cat([e.action, e.previous], 1)),
                    ObservationTerm("goal", 3, "", RlNavEnv.goal_polar),
                    ObservationTerm("goal_yaw", 2, "", lambda e: torch.stack([torch.sin(e.yaw_seen), torch.cos(e.yaw_seen)], 1)),
                    ObservationTerm("holding", 1, "", lambda e: e.held),
                ],
                "critic": [  # critic 만 더 본다
                    ObservationTerm("pose_error", 3, "m, rad", lambda e: e.pose_error),
                    ObservationTerm("velocity", 2, "m/s, rad/s", lambda e: e.velocity),
                    ObservationTerm("clearance", 1, "m", lambda e: e.clearance[:, None]),
                    ObservationTerm("physics", 3, "곱", lambda e: e.varied),
                    ObservationTerm("delay", 1, "틱", lambda e: e.delay[:, None].float()),
                ],
            },
            rewards=reward_terms(cfg.rewards),
            terminations=[
                TerminationTerm("contact", lambda e: e.hit),
                TerminationTerm("arrive", lambda e: e.arrived & ~e.hit),
                TerminationTerm("time_out", lambda e: e.steps >= e.max_steps, truncated=True),
            ],
            events=[EventTerm("scene", RlNavEnv.choose), EventTerm("physics", RlNavEnv.vary), EventTerm("place", RlNavEnv.put)],
        )

    def goal_polar(self):
        distance = self.goal_seen.norm(dim=1, keepdim=True)
        return torch.cat([distance, self.goal_seen.flip(1) / distance.clamp(min=1e-3)], 1)

    def raw(self, world):
        """지금 관측을 만든 센서 원본값 (세상 하나). 빈 라이다 줄은 null. 자리는 map 기준 추정값이다."""
        scene = int(self.scene[world])
        pose = torch.cat([self.position[world], self.yaw[world : world + 1]]) + self.pose_error[world]
        return {
            "pose": pose.tolist(),
            "path": self.way[world, : self.way_last[world] + 1].tolist(),
            "goal": self.command.goal[scene].tolist(),
            "scan": [r if math.isfinite(r) else None for r in self.scan[world].tolist()],
            "odom": self.odom[world].tolist(),
            "imu": self.world.qvel[world, self.base_v + 5].item(),
            "previous_actions": [self.action[world].tolist(), self.previous[world].tolist()],
            "holding": bool(self.held[world, 0]),
        }

    def edit_samples(self, samples):
        """시뮬 라이다는 0.12 m 보다 가까운 줄을 안 보낸다 (진짜 LDS-03 은 보낸다): 빈 줄 하나를 0.08 로 적는다. 빈 것과 같으니 관측은 그대로다."""
        scan = next(s["raw"]["scan"] for s in samples if None in s["raw"]["scan"])
        scan[scan.index(None)] = 0.08

    # ── 되돌리기 ──────────────────────────────────────────────

    def choose(self, mask):
        if not self.cfg.command.fixed:
            self.scene = torch.where(mask, self.command.sample(self.num_envs, self.random), self.scene)

    def put(self, mask):
        """로봇 · 상자를 장면대로 놓는다."""
        qpos = self.qpos0.repeat(self.num_envs, 1)
        poses = [(self.base_q, self.command.start[self.scene])] + [(q, self.command.boxes[self.scene, k]) for k, q in enumerate(self.box_q)]
        for q, pose in poses:
            qpos[:, q : q + 2] = pose[:, :2]
            qpos[:, q + 3 : q + 7] = torch.stack([torch.cos(pose[:, 2] / 2), 0 * pose[:, 2], 0 * pose[:, 2], torch.sin(pose[:, 2] / 2)], 1)
        self.world.set_state(mask, qpos, torch.zeros_like(self.world.qvel))
        c, scene = self.command, self.scene[mask]
        self._follow(mask.nonzero()[:, 0], c.path[scene], c.last[scene], c.way[scene], c.way_last[scene])
        self.waiting[mask], self.replans[mask], self.passed[mask] = False, 0, 0.0
        if self.planner:
            self.marks[mask] = False
        for actuator, q in self.arm.items():  # 팔은 주행 자세를 지킨다
            self.world.ctrl[:, actuator] = self.qpos0[q]
        self.smoothed[mask] = self.previous[mask] = self.earlier[mask] = 0.0
        self.contact.reset(mask)

    def vary(self, mask):
        """물리값 · 손의 짐 · 지연 · 위치 추정 오차."""
        r, d = self.cfg.randomize, self.default
        scale = torch.cat([self.uniform(*r.wheel_friction, 1), self.uniform(*r.wheel_gain, 1), self.uniform(*r.body_mass, 1)], 1)
        held = self.command.holding[self.scene, None].float()
        self.varied[mask], self.held[mask] = scale[mask], held[mask]
        # shortcut: invweight0 · subtreemass 는 다시 셈하지 않는다 (±10 % 무게에서 접촉 부드러움만 조금 다르다). 무게를 크게 흔들면 mj_setConst 를 부른다
        mass = d["body_mass"].repeat(self.num_envs, 1)
        mass[:, self.base_body] *= scale[:, 2]
        mass[:, self.hand_body] += self.uniform(*r.load) * held[:, 0]
        friction = d["geom_friction"].repeat(self.num_envs, 1, 1)
        friction[:, self.wheel_geoms, 0] *= scale[:, :1]
        gain, bias = (d[name].repeat(self.num_envs, 1, 1) for name in ("actuator_gainprm", "actuator_biasprm"))
        for value in (gain, bias):
            value[:, self.wheels] *= scale[:, 1, None, None]
        for name, value in zip(VARIED, (mass, friction, gain, bias)):
            self.world.field(name)[mask] = value[mask]
        low, high = r.delay_ticks
        self.delay[mask] = torch.randint(low, high + 1, (self.num_envs,), generator=self.random, device=self.device)[mask]
        error = torch.cat([self.normal(r.pose_sigma[0], 2), self.normal(r.pose_sigma[1], 1)], 1)
        self.pose_error[mask] = error[mask]
        self.covered[mask] = (self.uniform(0, 1, 1) < self.cfg.scan.blocked_ratio)[mask]
        if r.wheel_ratio:
            low, high = torch.tensor(r.wheel_ratio, device=self.device).T
            self.ratio[mask] = (low + (high - low) * self.uniform(0, 1, 1))[mask]

    # ── 한 걸음 ──────────────────────────────────────────────

    def step(self, raw):
        self.earlier, self.previous = self.previous, self.action.clone()
        return super().step(raw)

    def apply_action(self, tick):
        """지연 → velocity_smoother → collision_monitor → 바퀴."""
        late = (self.delay - tick)[:, None]
        target = torch.where(late <= 0, self.action, torch.where(late <= self.cfg.ticks, self.previous, self.earlier))
        s = self.cfg.velocity_smoother
        limit = torch.tensor([s.max_linear_accel, s.max_angular_accel], device=self.device) * self.tick_dt
        self.smoothed = approach(self.smoothed, target * ~self.waiting[:, None], limit)
        v, w = self.collision_monitor(self.smoothed).unbind(1)
        turn = w * self.cfg.robot.wheel_separation / 2
        self.world.ctrl[:, self.wheels] = torch.stack([v - turn, v + turn], 1) / self.cfg.robot.wheel_radius * self.ratio

    def collision_monitor(self, command):
        """srf-nav CollisionMonitorNode::check: 정지 · 감속 다각형 가운데 더 느린 쪽."""
        c = self.cfg.collision_monitor
        v, w = command.unbind(1)
        still = v.abs() < 1e-6
        free = still & (self.nearest >= c.rotation_clearance)
        stop_v = torch.where(v < 0, v * c.reverse_escape_ratio, 0.0)
        stop_w = torch.where(v < 0, w * c.reverse_escape_ratio, torch.where(free, w * c.rotation_escape_ratio, 0.0))
        slow_v, slow_w = v * c.slowdown_ratio, torch.where(still, w, w * c.slowdown_ratio)
        for inside, new_v, new_w in ((self.in_stop, stop_v, stop_w), (self.in_slow, slow_v, slow_w)):
            slower = inside & ((new_v.abs() < v.abs()) | ((new_v.abs() == v.abs()) & (new_w.abs() < w.abs())))
            v, w = torch.where(slower, new_v, v), torch.where(slower, new_w, w)
        if self.turn_shapes:  # 맞는 다각형이 없거나 그 안에 점이 있으면 선다. 물러나기 · 제자리 회전의 예외도 없다 (nav2 와 같다)
            low_v, high_v, low_w, high_w = self.turn_ranges.unbind(1)
            holds = (command[:, :1] >= low_v) & (command[:, :1] <= high_v) & (command[:, 1:] >= low_w) & (command[:, 1:] <= high_w)
            free = holds.any(1) & ~self.in_turn.gather(1, holds.int().argmax(1, keepdim=True))[:, 0]
            v, w = v * free, w * free
        return torch.stack([v, w], 1)

    @property
    def hit(self):
        return self.contact.touched

    def after_tick(self):
        self.contact.read()

    def update(self):
        self._sense()
        q, v = self.world.qpos[:, self.base_q :], self.world.qvel[:, self.base_v :]
        self.position, self.yaw = q[:, :2], 2 * torch.atan2(q[:, 6], q[:, 3])
        self.velocity = torch.stack([rotate(v[:, :2], -self.yaw)[:, 0], v[:, 5]], 1)
        boxes = torch.stack([self.world.qpos[:, a : a + 7] for a in self.box_q], 1)
        boxes = torch.cat([boxes[..., :2], 2 * torch.atan2(boxes[..., 6:], boxes[..., 3:4])], 2)
        self.clearance = self.gaps(torch.cat([self.position, self.yaw[:, None]], 1), boxes, self.held[:, 0] > 0)
        self.contact.touched |= (self.held[:, 0] > 0) & (self.clearance <= 0)  # 든 물건은 물리에 없다 (무게만): 몸이 겹치면 닿은 것으로 친다
        left, right = (self.world.qvel[:, a] * self.cfg.robot.wheel_radius for a in self.wheel_v)
        self.odom = torch.stack([(left + right) / 2, (right - left) / self.cfg.robot.wheel_separation], 1)

        # 참 자리로 셈하는 것 (보상 · 종료). 이번 걸음에 나아간 거리는 이번 걸음까지 따라온 길에서 잰다
        progress, self.off_path = self._along(self.path, self.position)
        self.advance = torch.where(self.steps > 0, progress - self.progress, 0.0)  # 앞뒤로 흔들면 0 이 된다
        self.progress = progress
        if self.planner:
            self._replan()
            for action in (self.action, self.previous, self.earlier):  # 다시 달릴 때 정책은 앞 출력 0 에서 시작한다 (rl_nav_controller.cpp: 0.5 s 넘게 쉬면 지운다)
                action[self.waiting] = 0.0
        path, last = self.path, self.last
        goal = self.command.goal[self.scene]
        g = self.cfg.goal
        self.goal_distance = (goal[:, :2] - self.position).norm(dim=1)
        self.arrived = (self.goal_distance < g.xy_tolerance) & (wrap(goal[:, 2] - self.yaw).abs() < g.yaw_tolerance)

        # 로봇이 아는 자리로 셈하는 것 (관측)
        seen, seen_yaw = self.position + self.pose_error[:, :2], self.yaw + self.pose_error[:, 2]
        nearest = (path - seen[:, None]).square().sum(2).argmin(1)
        stride = round(self.cfg.path.ahead_step / self.cfg.path.spacing)
        index = nearest[:, None] + stride * torch.arange(1, self.cfg.path.ahead_points + 1, device=self.device)
        points = path.gather(1, torch.minimum(index, last[:, None])[..., None].expand(-1, -1, 2))
        self.ahead = rotate(points - seen[:, None], -seen_yaw[:, None])
        self.goal_seen, self.yaw_seen = rotate(goal[:, :2] - seen, -seen_yaw), wrap(goal[:, 2] - seen_yaw)

    def _follow(self, worlds, path, last, way, way_last):
        """길을 바꾼다. 모자라는 자리는 끝점으로 채운다."""
        for mine, new in ((self.path, path), (self.way, way)):
            if new.shape[1] > mine.shape[1]:
                raise ValueError(f"길의 점 {new.shape[1]} > replan.max_points {mine.shape[1]}")
            mine[worlds] = torch.cat([new, new[:, -1:].expand(-1, mine.shape[1] - new.shape[1], -1)], 1)
        self.last[worlds], self.way_last[worlds] = last, way_last

    def _replan(self):
        """앱의 다시 계획하기: 라이다가 본 칸을 쌓고 (obstacle_layer), 1 s 마다 길이 막혔으면 (is_path_valid) 로봇 자리에서 다시 낸다.
        길이 없거나 새 길도 막혔으면 서서 1 s 마다 다시 묻는다. 로봇이 아는 자리로 셈한다.
        shortcut: 앱의 물러나기 (8 s 뒤 back_out) 와 목표 포기 (20 s) 는 없다. 판이 끝날 때까지 기다린다."""
        c, p = self.cfg.replan, self.planner
        seen, yaw = self.position + self.pose_error[:, :2], self.yaw + self.pose_error[:, 2]
        hit = (self.scan >= self.cfg.scan.range_min) & (self.scan <= self.cfg.scan.range_max)
        reach = torch.where(hit, self.scan, torch.inf).clamp(max=c.raytrace_max_range)
        local = rotate(p.centers.flatten(0, 1) - seen[:, None], -yaw[:, None]) - torch.tensor([self.scan_x, 0.0], device=self.device)
        beam = (torch.atan2(local[..., 1], local[..., 0]) * BEAMS / (2 * math.pi)).round().long() % BEAMS
        passed = local.norm(dim=2) < reach.gather(1, beam)
        near = hit & (self.scan <= c.obstacle_max_range)
        points = rotate(torch.stack(self._points(torch.where(near, self.scan, 0.0)), 2), yaw[:, None]) + seen[:, None]
        cell, inside = p.cell(points)
        flat = (cell[..., 1] * p.width + cell[..., 0]).where(near & inside, 0)
        new = torch.zeros(self.num_envs, p.height * p.width, dtype=torch.long, device=self.device).scatter_add_(1, flat, (near & inside).long()) > 0
        self.marks = ((self.marks.flatten(1) & ~passed) | new).view_as(self.marks)

        due = ((self.steps + torch.arange(self.num_envs, device=self.device)) % self.replan_steps == 0) | (self.steps == 0)
        due = due.nonzero()[:, 0]
        body = self.held[due, 0].long()
        shape = self.bodies[body]
        edge, to = shape.roll(-1, 1) - shape, local[due][:, :, None] + torch.tensor([self.scan_x, 0.0], device=self.device) - shape[:, None]
        under = (edge[:, None, :, 0] * to[..., 1] - edge[:, None, :, 1] * to[..., 0] >= 0).all(2)  # 몸이 선 칸은 비었다 (footprint_clearing)
        costs = p.costs(self.marks[due] & ~under.view(-1, p.height, p.width), body)
        blocked = self.waiting[due] | ~p.valid(costs, self.way[due], self.way_last[due], seen[due])
        due, costs = due[blocked], costs[blocked]
        if not len(due):
            return
        way, last, found = p.plan(costs, seen[due], self.command.goal[self.scene[due], :2])
        way, last = torch.cat([way, way[:, -1:]], 1).float(), last.clamp(min=1)  # 시작 칸 = 목표 칸이어도 점 둘
        way[:, 0] = seen[due]
        way[torch.arange(len(due), device=self.device), last] = self.command.goal[self.scene[due], :2]
        way = torch.where((torch.arange(way.shape[1], device=self.device) > last[:, None])[..., None], self.command.goal[self.scene[due], None, :2], way)
        found &= p.valid(costs, way, last, seen[due])
        self.waiting[due] = ~found
        due, way, last = due[found], way[found], last[found]
        if len(due):
            self._follow(due, *resample(way, last, self.cfg.path.spacing), way, last)
            self.replans[due] += 1
            now = self._along(self.path[due], self.position[due])[0]
            self.passed[due] += self.progress[due] - now  # 앞 길들에서 온 거리 (채점이 더한다)
            self.progress[due] = now

    def _along(self, path, position):
        """길을 따라 온 거리와 길까지의 거리 (선분에 내린 발).
        shortcut: 벽을 안 보고 가장 가까운 선분을 고른다. 길이 굽은 곳을 질러가면 한 걸음에 0.4 m 까지 뛴다 (되돌아가면 도로 빠져 쌓이지는 않는다).
        벽 너머로 뛰는 것이 배우기를 흐리면 앞 걸음의 자리 둘레에서만 찾는다."""
        a, step = path[:, :-1], path[:, 1:] - path[:, :-1]
        length = step.norm(dim=2)
        t = (((position[:, None] - a) * step).sum(2) / length.square().clamp(min=1e-9)).clamp(0, 1)
        gap = (a + t[..., None] * step - position[:, None]).norm(dim=2)
        gap = torch.where(length > 1e-6, gap, torch.inf)  # 끝을 채운 빈 선분은 뺀다
        best = gap.argmin(1, keepdim=True)
        before = torch.cumsum(length, 1) - length
        return (before + t * length).gather(1, best)[:, 0], gap.gather(1, best)[:, 0]

    def gaps(self, pose, boxes, holding):
        """몸과 가장 가까운 벽 · 통 · 상자 사이의 틈 (세상,). 라이다가 아니라 참 자리로: 라이다 높이보다 낮은 것 (통 앞턱) 과 가려진 뒤도 센다.
        pose: 로봇 (세상, 3), boxes: (세상, 상자, 3), holding: (세상,). 높이는 안 가른다: 든 물건이 상자 위로 지나갈 수 있어도 닿는 것으로 본다 (안전한 쪽)."""
        body = rotate(self.bodies[holding.long()], pose[:, 2:]) + pose[:, None, :2]
        solids = rotate(rectangle(self.box), boxes[..., 2:]) + boxes[..., None, :2]
        solids = torch.cat([self.walls.expand(len(pose), -1, -1, -1), solids], 1)
        return gap(body[:, None], solids).amin(1)

    def _points(self, r):
        return r * self.beams[:, 0] + self.scan_x, r * self.beams[:, 1]

    def _sense(self):
        s, m = self.cfg.scan, self.cfg.collision_monitor
        true = self.lidar.read()
        scan = torch.where((true < s.range_min) | (true > s.range_max) | (self.blocked & self.covered), torch.inf, true)
        scan = torch.where(self.uniform(0, 1, BEAMS) < s.dropout, torch.inf, scan + self.normal(s.sigma, BEAMS))
        self.scan = scan
        self.bins = torch.where(scan < s.range_min, torch.inf, scan).reshape(self.num_envs, BINS, -1).amin(2).clamp(max=s.range_max)
        used = (scan >= s.range_min) & (scan <= m.max_observation_range)
        x, y = self._points(torch.where(used, scan, 0.0))
        longer = self.held * self.reach  # 물건을 들면 두 다각형도 앞으로 그만큼 길다 (앱과 같다)
        count = lambda front, side: (used & (x >= 0) & (x <= front + longer) & (y.abs() <= side)).sum(1) >= m.min_points
        self.in_stop, self.in_slow = count(*m.stop), count(*m.slow)
        self.nearest = torch.where(used, torch.hypot(x, y), torch.inf).amin(1)
        if self.turn_shapes:
            self.in_turn = torch.stack([(used & inside(x, y, shape)).sum(1) >= m.min_points for shape in self.turn_shapes], 1)
