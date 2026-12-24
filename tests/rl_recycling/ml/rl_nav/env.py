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

import torch
from robot_cfg import ARM, GRIPPER
from srf_gym.articulation import Articulation
from srf_gym.control import approach
from srf_gym.envs.base_env import BaseEnv
from srf_gym.sensors import ContactSensor, RayCaster
from srf_gym.terms import ActionTerm, EventTerm, ObservationTerm, TerminationTerm

from .command import BOXES, RlNavCommand, rotate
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
        self.command = RlNavCommand(cfg.command, self.folder / cfg.scene.path / cfg.command.scenes, cfg.path.spacing, cfg.robot.footprint[3], device)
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
        # 도는 쪽마다 다른 정지 다각형 (srf-nav 의 velocity_polygon). 적지 않으면 끔. 차례대로 보고 명령이 처음 들어맞는 것 하나만 쓴다
        turn = cfg.collision_monitor.turn
        self.turn_shapes = [torch.tensor(t["points"], device=device).reshape(-1, 2) for t in turn]
        self.turn_ranges = torch.tensor([[t[k] for k in ("linear_min", "linear_max", "theta_min", "theta_max")] for t in turn], device=device).reshape(-1, 4)
        self.default = {name: world.field(name)[0].clone() for name in VARIED}

        self.scene = torch.arange(n, device=device) % self.command.count
        zeros = lambda *shape, **kw: torch.zeros(n, *shape, device=device, **kw)
        self.smoothed, self.previous = zeros(2), zeros(2)  # velocity_smoother 의 지금 값 · 앞 걸음의 행동
        self.delay, self.held, self.pose_error, self.varied = zeros(dtype=torch.long), zeros(1), zeros(3), zeros(3)
        self.covered = zeros(1, dtype=torch.bool)
        self.progress, self.advance = zeros(), zeros()
        if not cfg.command.fixed:
            self.command.weigh(self.start_clearance())

        self.set_terms(
            actions=[ActionTerm("linear_velocity", "m/s", *cfg.action.linear), ActionTerm("angular_velocity", "rad/s", *cfg.action.angular)],
            observations={
                "policy": [  # 이름 · 차례 · 크기 · 단위 = tests/rl_recycling 의 nav_spec()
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
            events=[EventTerm("physics", RlNavEnv.vary), EventTerm("scene", RlNavEnv.place)],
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
            "path": self.command.ways[scene].tolist(),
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

    def start_clearance(self):
        """장면마다 출발 자리에서 몸과 벽 · 상자 사이의 틈."""
        out = []
        for first in range(0, self.command.count, self.num_envs):
            self.scene = torch.arange(first, first + self.num_envs, device=self.device) % self.command.count
            self.put(torch.ones(self.num_envs, dtype=torch.bool, device=self.device))
            out.append(self._ranges()[1])
        return torch.cat(out)[: self.command.count]

    def place(self, mask):
        """장면을 골라 로봇 · 상자를 놓는다."""
        if not self.cfg.command.fixed:
            self.scene = torch.where(mask, self.command.sample(self.num_envs, self.random), self.scene)
        self.put(mask)

    def put(self, mask):
        qpos = self.qpos0.repeat(self.num_envs, 1)
        poses = [(self.base_q, self.command.start[self.scene])] + [(q, self.command.boxes[self.scene, k]) for k, q in enumerate(self.box_q)]
        for q, pose in poses:
            qpos[:, q : q + 2] = pose[:, :2]
            qpos[:, q + 3 : q + 7] = torch.stack([torch.cos(pose[:, 2] / 2), 0 * pose[:, 2], 0 * pose[:, 2], torch.sin(pose[:, 2] / 2)], 1)
        self.world.set_state(mask, qpos, torch.zeros_like(self.world.qvel))
        for actuator, q in self.arm.items():  # 팔은 주행 자세를 지킨다
            self.world.ctrl[:, actuator] = self.qpos0[q]
        self.smoothed[mask] = self.previous[mask] = 0.0
        self.contact.reset(mask)

    def vary(self, mask):
        """물리값 · 손의 짐 · 지연 · 위치 추정 오차."""
        r, d = self.cfg.randomize, self.default
        scale = torch.cat([self.uniform(*r.wheel_friction, 1), self.uniform(*r.wheel_gain, 1), self.uniform(*r.body_mass, 1)], 1)
        held = (self.uniform(0, 1, 1) < r.load_ratio).float()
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

    # ── 한 걸음 ──────────────────────────────────────────────

    def step(self, raw):
        self.previous = self.action.clone()
        return super().step(raw)

    def apply_action(self, tick):
        """지연 → velocity_smoother → collision_monitor → 바퀴."""
        target = torch.where((self.delay <= tick)[:, None], self.action, self.previous)
        s = self.cfg.velocity_smoother
        limit = torch.tensor([s.max_linear_accel, s.max_angular_accel], device=self.device) * self.tick_dt
        self.smoothed = approach(self.smoothed, target, limit)
        v, w = self.collision_monitor(self.smoothed).unbind(1)
        turn = w * self.cfg.robot.wheel_separation / 2
        self.world.ctrl[:, self.wheels] = torch.stack([v - turn, v + turn], 1) / self.cfg.robot.wheel_radius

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
        left, right = (self.world.qvel[:, a] * self.cfg.robot.wheel_radius for a in self.wheel_v)
        self.odom = torch.stack([(left + right) / 2, (right - left) / self.cfg.robot.wheel_separation], 1)

        # 참 자리로 셈하는 것 (보상 · 종료)
        path, last = self.command.path[self.scene], self.command.last[self.scene]
        progress, self.off_path = self._along(path, self.position)
        self.advance = torch.where(self.steps > 0, progress - self.progress, 0.0)  # 앞뒤로 흔들면 0 이 된다
        self.progress = progress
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

    def _ranges(self):
        """라이다 줄마다의 참 거리와, 몸에서 가장 가까운 것까지의 틈."""
        box = self.cfg.robot.footprint
        true = self.lidar.read()
        x, y = self._points(true)  # 빈 줄은 inf · 0 = nan 이 될 수 있다: 아래 nan_to_num
        outside = torch.hypot((x - x.clamp(box[0], box[1])), (y - y.clamp(box[2], box[3])))
        return true, torch.nan_to_num(outside, nan=torch.inf, posinf=torch.inf).amin(1).clamp(max=self.cfg.scan.range_max)

    def _points(self, r):
        return r * self.beams[:, 0] + self.scan_x, r * self.beams[:, 1]

    def _sense(self):
        s, m = self.cfg.scan, self.cfg.collision_monitor
        true, self.clearance = self._ranges()
        scan = torch.where((true < s.range_min) | (true > s.range_max) | (self.blocked & self.covered), torch.inf, true)
        scan = torch.where(self.uniform(0, 1, BEAMS) < s.dropout, torch.inf, scan + self.normal(s.sigma, BEAMS))
        self.scan = scan
        self.bins = torch.where(scan < s.range_min, torch.inf, scan).reshape(self.num_envs, BINS, -1).amin(2).clamp(max=s.range_max)
        used = (scan >= s.range_min) & (scan <= m.max_observation_range)
        x, y = self._points(torch.where(used, scan, 0.0))
        count = lambda front, side: (used & (x >= 0) & (x <= front) & (y.abs() <= side)).sum(1) >= m.min_points
        self.in_stop, self.in_slow = count(*m.stop), count(*m.slow)
        self.nearest = torch.where(used, torch.hypot(x, y), torch.inf).amin(1)
        if self.turn_shapes:
            self.in_turn = torch.stack([(used & inside(x, y, shape)).sum(1) >= m.min_points for shape in self.turn_shapes], 1)
