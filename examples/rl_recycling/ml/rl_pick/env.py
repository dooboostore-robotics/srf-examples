"""RlPickEnv — 손이 물건 위 8 cm 에 온 때부터 닫을 자리에 설 때까지. 그 뒤 닫기 · 들기 · 주행 자세로 접기는 미션이 하는 대로
정해진 동작이 하고, 다 접었을 때 물건이 손에 있는지로 채점한다.

정책이 보는 값 (C++ 이 똑같이 만들어야 한다). 자리는 모두 base_link 기준:
  joint_position    잰 joint1 … joint4 (rad)
  gripper_position  잰 gripper_left_joint (m)
  tip_to_grasp      쥘 자리 (내려가기 시작할 때 미션이 준 목표) − 지금 손끝 (잰 관절에서 셈한 end_effector_link)
  tip_pitch         손끝이 아래로 숙인 각 (rad)
  object_age        물건 자리를 마지막으로 본 뒤 지난 시간 (s) = 내려가기 시작한 뒤 지난 시간
  previous_action   바로 앞 정책 출력 다섯 (joint_delta 넷, finish). 처음은 0
행동:
  joint_delta       관절 목표에 더할 값 (rad). 목표의 처음 값은 잰 관절. 더한 뒤 잰 관절 ± max_lead, 관절 한도로 자르고,
                    손끝이 min_tip_z 아래로 가는 목표면 이번 것은 버린다. arm_servo/joint_target 으로 보낸다
  finish            0 보다 크면 이번 joint_delta 는 쓰지 않고 끝낸다 → 미션이 닫는다
"""
import math
from pathlib import Path

import numpy as np
import torch
from robot_cfg import ARM, GRIPPER
from srf_gym.articulation import Articulation
from srf_gym.control import VelocityProfile
from srf_gym.envs.base_env import BaseEnv
from srf_gym.sensors import ContactSensor
from srf_gym.terms import ActionTerm, EventTerm, ObservationTerm, TerminationTerm

from .command import RlPickCommand
from .reward import APPROACH, CARRY, CLOSE, LIFT, reward_terms

VARIED = ("body_gravcomp", "geom_friction")
SHOULDER_X, SHOULDER_Z = -0.080, 0.1675  # joint2 축 (base_link)
UPPER, FORE, HAND = (0.024, 0.128), 0.124, 0.126  # link3 → link4 · link4 → link5 · link5 → 손끝


def forward(q):
    """관절 넷 → 손끝 (x, y, z, 숙임), base_link."""
    a, b, c = q[..., 1], q[..., 1] + q[..., 2], q[..., 1] + q[..., 2] + q[..., 3]
    r = UPPER[0] * torch.cos(a) + UPPER[1] * torch.sin(a) + FORE * torch.cos(b) + HAND * torch.cos(c)
    z = SHOULDER_Z - UPPER[0] * torch.sin(a) + UPPER[1] * torch.cos(a) - FORE * torch.sin(b) - HAND * torch.sin(c)
    return torch.stack([SHOULDER_X + r * torch.cos(q[..., 0]), r * torch.sin(q[..., 0]), z, c], -1)


def inverse(tip):
    """손끝 (x, y, z, 숙임) → 관절 넷 (팔꿈치 위) 과 닿는지. grasp.hpp 의 arm_reaches 와 같은 식 · 한도."""
    x, y, z, pitch = tip.unbind(-1)
    a, e0 = math.hypot(*UPPER), math.atan2(UPPER[1], UPPER[0])
    wx = torch.hypot(y, x - SHOULDER_X) - HAND * torch.cos(pitch)
    wz = z - SHOULDER_Z + HAND * torch.sin(pitch)
    cosine = (wx * wx + wz * wz - a * a - FORE * FORE) / (2 * a * FORE)
    gamma = torch.acos(cosine.clamp(-1, 1))
    alpha = torch.atan2(wz, wx) + torch.atan2(FORE * torch.sin(gamma), a + FORE * torch.cos(gamma))
    q2, q3 = e0 - alpha, gamma - e0
    q = torch.stack([torch.atan2(y, x - SHOULDER_X), q2, q3, pitch - q2 - q3], -1)
    low, high = (torch.tensor(v, device=q.device) * math.pi for v in ((-1.0, -0.57, -0.3, -0.57), (1.0, 0.5, 0.44, 0.65)))
    return q, (cosine.abs() <= 1) & ((q >= low) & (q <= high)).all(-1)


def wrist(tip, prefer_deg):
    """미션의 wrist_order: −60 … 90° 를 5° 마다 보아 닿는 것 가운데 prefer 에 가장 가까운 각 (rad). 없으면 60°."""
    angles = torch.arange(-60.0, 91.0, 5.0, device=tip.device)
    every = torch.cat([tip[:, None].expand(-1, len(angles), -1), torch.deg2rad(angles)[None, :, None].expand(len(tip), -1, 1)], -1)
    off = torch.where(inverse(every)[1], (angles - prefer_deg[:, None]).abs(), torch.inf)
    best = off.min(1)
    return torch.deg2rad(torch.where(best.values.isfinite(), angles[best.indices], 60.0))


def multiply(a, b):
    """쿼터니언 곱 (w x y z)."""
    aw, ax, ay, az = a.unbind(-1)
    bw, bx, by, bz = b.unbind(-1)
    return torch.stack([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw], -1)


def turn(axis, angle):
    q = torch.zeros(*angle.shape, 4, device=angle.device)
    q[..., 0], q[..., 1 + axis] = torch.cos(angle / 2), torch.sin(angle / 2)
    return q


class RlPickEnv(BaseEnv):
    folder = Path(__file__).resolve().parent
    varied_fields = VARIED

    def __init__(self, cfg):
        super().__init__(cfg)
        world, m, device, n = self.world, self.world.model, self.device, self.num_envs
        items = [line.split() for line in (self.folder / cfg.scene.path / "items.txt").read_text().splitlines()]
        self.shapes = [i[1] for i in items]
        self.command = RlPickCommand(cfg.command, cfg.mission.pick_x, self.shapes)
        self.item_body = torch.tensor([m.body(i[0]).id for i in items], device=device)
        self.item_q = torch.tensor([m.jnt_qposadr[m.body(i[0]).jntadr[0]] for i in items], device=device)
        self.length, self.diameter, self.thin, self.wide = torch.tensor([[float(v) for v in i[3:7]] for i in items], device=device).T
        self.robot = Articulation(m, "base_footprint")
        self.base_q = self.robot.root_q
        self.arm_q, self.arm_u = self.robot.joint_q(*ARM), self.robot.actuators(*ARM)
        self.grip_q, self.grip_u = self.robot.joint_q(*(f"{name}_joint" for name in GRIPPER)), self.robot.actuators(*GRIPPER)
        robot = np.array([m.body(b).rootid[0] == m.body("base_footprint").id for b in range(m.nbody)])
        finger = np.isin(m.geom_bodyid, [m.body(f"gripper_{s}_link").id for s in ("left", "right")])
        solid = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
        items_geom = np.isin(m.geom_bodyid, self.item_body.cpu().numpy())
        mask = lambda v: torch.from_numpy(v).to(device)
        self.finger_geoms, self.item_geoms = mask(finger & solid), mask(items_geom)
        self.hand_on_item = ContactSensor(world, mask(robot[m.geom_bodyid] & ~finger & solid), self.item_geoms)
        self.finger_on_floor = ContactSensor(world, self.finger_geoms, mask((m.geom_bodyid == 0) & solid))
        self.default_friction = world.field("geom_friction")[0].clone()

        zeros = lambda *shape, **kw: torch.zeros(n, *shape, device=device, **kw)
        self.kind = torch.arange(n, device=device) % len(items)
        self.lying = (torch.arange(n, device=device) // len(items)) % 2 == 1
        self.phase, self.clock, self.wait = (zeros(dtype=torch.long) for _ in range(3))
        self.target, self.above = zeros(4), zeros(4)      # 관절 목표 · 위 자리의 손끝
        self.grasp, self.true_grasp, self.pitch = zeros(3), zeros(3), zeros()  # 미션이 준 쥘 자리 · 참 쥘 자리 · 손목 각
        self.origin, self.origin_joints = zeros(4), zeros(4)  # 들기 · 접기를 시작한 손끝 · 관절
        self.previous, self.friction, self.lying_off = zeros(5), zeros(1), zeros()
        self.closed = zeros(dtype=torch.bool)
        self.item = self.start_item = zeros(3)
        self.touched, self.lifted, self.done = (zeros(dtype=torch.bool) for _ in range(3))
        self.closer, self.push, self.distance, self.pushed = zeros(), zeros(), zeros(), zeros()
        arm = cfg.robot
        self.lower, self.upper = torch.tensor(np.array([m.joint(name).range for name in ARM]).T, dtype=torch.float, device=device)  # URDF 의 한계 = 앱의 kArmLower · kArmUpper
        self.servo, self.motor = VelocityProfile(zeros(4), *arm.servo), VelocityProfile(zeros(4), *arm.motor)
        self.approach_steps = round(cfg.action.approach_s * self.rate_hz)
        self.close_steps = round(cfg.mission.close_s * self.rate_hz)
        self.lift_steps = math.ceil(cfg.mission.pre_grasp / cfg.mission.descend_speed * self.rate_hz) + 5
        self.carry_pose, self.carry_steps = torch.tensor(cfg.mission.carry, device=device), round(cfg.mission.carry_s * self.rate_hz)

        delta = cfg.action.joint_delta
        self.set_terms(
            actions=[ActionTerm("joint_delta", "rad", -delta, delta, 4), ActionTerm("finish", "", -1.0, 1.0)],
            observations={
                "policy": [  # 이름 · 차례 · 크기 · 단위 = examples/rl_recycling 의 pick_spec()
                    ObservationTerm("joint_position", 4, "rad", lambda e: e.joints),
                    ObservationTerm("gripper_position", 1, "m", lambda e: e.world.qpos[:, e.grip_q[:1]]),
                    ObservationTerm("tip_to_grasp", 3, "m", lambda e: e.grasp - e.tip[:, :3]),
                    ObservationTerm("tip_pitch", 1, "rad", lambda e: e.tip[:, 3:]),
                    ObservationTerm("object_age", 1, "s", lambda e: e.steps[:, None] * e.dt),
                    ObservationTerm("previous_action", 5, "", lambda e: e.action),
                ],
                "critic": [  # critic 만 더 본다
                    ObservationTerm("true_grasp", 3, "m", lambda e: e.true_grasp + e.item - e.start_item - e.tip[:, :3]),
                    ObservationTerm("moved", 3, "m", lambda e: e.item - e.start_item),
                    ObservationTerm("shape", 5, "m", lambda e: torch.stack([e.lying.float(), e.length[e.kind], e.diameter[e.kind], e.thin[e.kind], e.pitch], 1)),
                    ObservationTerm("phase", 2, "", lambda e: torch.stack([e.phase.float(), e.clock * e.dt], 1)),
                    ObservationTerm("friction", 1, "곱", lambda e: e.friction),
                ],
            },
            rewards=reward_terms(cfg.rewards),
            terminations=[
                TerminationTerm("lifted", lambda e: e.done & e.lifted),
                TerminationTerm("missed", lambda e: e.done & ~e.lifted),
                TerminationTerm("pushed_away", lambda e: (e.phase == APPROACH) & (e.pushed > 0.15)),
                TerminationTerm("time_out", lambda e: (e.phase == APPROACH) & (e.steps >= e.approach_steps), truncated=True),
            ],
            events=[EventTerm("physics", RlPickEnv.vary), EventTerm("item", RlPickEnv.place)],
        )

    def raw(self, world):
        """지금 관측을 만든 원본값 (세상 하나). grasp 는 미션이 준 내리기 목표의 자리 (base_link)."""
        return {
            "joint_states": {name: self.world.qpos[world, q].item() for name, q in zip(("joint1", "joint2", "joint3", "joint4", "gripper_left_joint"), self.arm_q + self.grip_q[:1])},
            "grasp": self.grasp[world].tolist(),
            "since_seen": self.steps[world].item() * self.dt,
            "previous_action": self.action[world].tolist(),
        }

    # ── 되돌리기 ──────────────────────────────────────────────

    def vary(self, mask):
        r = self.cfg.randomize
        self.friction[mask] = self.uniform(*r.friction, 1)[mask]
        both = (self.finger_geoms | self.item_geoms)
        value = self.default_friction.repeat(self.num_envs, 1, 1)
        value[:, both, 0] *= self.friction
        self.world.field("geom_friction")[mask] = value[mask]
        low, high = r.gripper_delay
        self.wait[mask] = torch.randint(low, high + 1, (self.num_envs,), generator=self.random, device=self.device)[mask]

    def place(self, mask):
        """물건을 앞에 놓고, 미션이 본 자리의 위 8 cm 에 손을 연 채로 세운다."""
        n, k = self.num_envs, self.cfg.mission
        # 로봇은 본 자리에 맞춰 선다: 본 자리가 앞에 있고 참 자리가 거기서 어긋난다 (거꾸로 하면 본 자리만으로 오차를 짐작할 수 있다)
        kind, lying, seen_x, seen_y = self.command.sample(n, self.random)
        if kind is not None:
            self.kind, self.lying = torch.where(mask, kind, self.kind), torch.where(mask, lying, self.lying)
        toward = torch.atan2(seen_y, seen_x - SHOULDER_X)
        along, across = self.look()
        x = seen_x - along * torch.cos(toward) + across * torch.sin(toward)
        y = seen_y - along * torch.sin(toward) - across * torch.cos(toward)
        boxy = self.thin[self.kind] > 0
        quarter = torch.randint(4, (n,), generator=self.random, device=self.device)
        roll = torch.where(boxy, quarter * math.pi / 2, self.uniform(-math.pi, math.pi))
        end = torch.where(self.uniform(0, 1) < 0.5, 0.0, math.pi)
        off = math.radians(self.cfg.randomize.lying_off_deg) * self.uniform(-1, 1)
        self.lying_off = torch.where(mask, off, self.lying_off)
        yaw = torch.where(self.lying, toward + end + off, self.uniform(-math.pi, math.pi))
        thick = torch.where(boxy, torch.where(quarter % 2 == 0, self.thin[self.kind], self.wide[self.kind]), self.diameter[self.kind])
        top = torch.where(self.lying, thick, self.length[self.kind])
        lie = multiply(turn(2, yaw), multiply(turn(1, 0 * yaw + math.pi / 2), turn(2, roll)))
        quat = torch.where(self.lying[:, None], lie, turn(2, yaw))

        # 미션의 grip_height · 손목 각
        height = torch.where(self.lying, (top * 0.3).clamp(*k.lying_z), torch.maximum(top / 2, top - k.standing_grip_below).clamp(max=k.standing_max_z))
        z = height - 0.010  # base_link 는 바닥에서 1 cm
        grasp, above = torch.stack([seen_x, seen_y, z], 1), torch.stack([seen_x, seen_y, z + k.pre_grasp], 1)
        prefer = torch.where(self.lying, k.wrist_lying, k.wrist_standing)
        above = torch.cat([above, wrist(above, prefer)[:, None]], 1)
        joints = inverse(above)[0]

        qpos = self.qpos0.repeat(n, 1)
        base, base_yaw = qpos[:, self.base_q : self.base_q + 2], 2 * torch.atan2(qpos[:, self.base_q + 6], qpos[:, self.base_q + 3])
        c, d = torch.cos(base_yaw), torch.sin(base_yaw)
        world, at = torch.arange(n, device=self.device), self.item_q[self.kind]
        for j in range(3):
            qpos[world[:, None], self.item_q[None] + j] = torch.tensor([8.0, 8.0, 1.0], device=self.device)[j] + (torch.arange(len(self.shapes), device=self.device) * 0.5 if j == 0 else 0.0)
        qpos[world, at], qpos[world, at + 1] = base[:, 0] + c * x - d * y, base[:, 1] + d * x + c * y
        qpos[world, at + 2] = top / 2 + 0.0005
        turned = multiply(turn(2, base_yaw), quat)
        for j in range(4):
            qpos[world, at + 3 + j] = turned[:, j]
        qpos[:, self.arm_q] = joints
        qpos[:, self.grip_q] = k.grip_open
        weightless = torch.ones(n, len(self.shapes), device=self.device)
        weightless[world, self.kind] = 0.0
        gravcomp = self.world.field("body_gravcomp")
        gravcomp[mask.nonzero(), self.item_body[None]] = weightless[mask]
        self.world.set_state(mask, qpos, torch.zeros_like(self.world.qvel))  # 물리값을 다 쓴 뒤에 (CpuWorld 는 여기서 옮긴다)

        self.world.ctrl[mask] = 0.0
        self.servo.reset(joints, mask), self.motor.reset(joints, mask)
        for value, new in ((self.target, joints), (self.above, above), (self.grasp, grasp), (self.pitch, wrist(grasp, prefer)),
                           (self.true_grasp, torch.stack([x, y, z], 1)), (self.phase, 0), (self.clock, 0), (self.previous, 0.0), (self.closed, False)):
            value[mask] = new[mask] if torch.is_tensor(new) else new

    def look(self):
        """본 자리 − 참 자리: 앞뒤 (팔 → 물건 방향), 좌우."""
        value = lambda name: torch.tensor([getattr(part, name) for part in (self.cfg.error.standing, self.cfg.error.lying)], device=self.device)[self.lying.long()].T
        return value("bias") + value("sigma") * self.normal(1.0, 2).T

    # ── 한 걸음 ──────────────────────────────────────────────

    def step(self, raw):
        self.previous = self.action.clone()
        action = self.actions(raw)
        going = self.phase == APPROACH
        finish = going & (action[:, 4] > 0)
        want = (self.target + action[:, :4]).clamp(self.lower, self.upper)
        lead = self.cfg.action.max_lead
        want = torch.minimum(torch.maximum(want, self.joints - lead), self.joints + lead)
        low = forward(want)[:, 2] + 0.010 < self.cfg.action.min_tip_z
        self.target = torch.where((going & ~finish & ~low)[:, None], want, self.target)
        self.target = torch.where(finish[:, None], self.joints, self.target)  # 미션은 지금 관절을 붙들고 닫는다
        # 들기: 위 자리로 곧게
        begin = (self.phase == CLOSE) & (self.clock >= self.close_steps)
        fold = (self.phase == LIFT) & (self.clock >= self.lift_steps)
        self.origin = torch.where(begin[:, None], self.tip, self.origin)
        self.origin_joints = torch.where(fold[:, None], self.target, self.origin_joints)
        self.clock = torch.where(finish | begin | fold, 0, self.clock + 1)
        self.phase = torch.where(finish, CLOSE, torch.where(begin, LIFT, torch.where(fold, CARRY, self.phase)))
        lifting, folding = self.phase == LIFT, self.phase == CARRY
        part = ((self.clock + 1) / (self.lift_steps - 5)).clamp(max=1.0)[:, None]
        self.target = torch.where(lifting[:, None], inverse(self.origin + part * (self.above - self.origin))[0], self.target)
        part = ((self.clock + 1) / (self.carry_steps - 5)).clamp(max=1.0)[:, None]
        self.target = torch.where(folding[:, None], self.origin_joints + part * (self.carry_pose - self.origin_joints), self.target)
        self.closed |= (self.phase == CLOSE) & (self.clock >= self.wait) | lifting | folding
        return super().step(raw)

    def apply_action(self, tick):
        self.last_tick = tick == self.cfg.ticks - 1
        command = self.motor.step(self.servo.step(self.target, self.tick_dt), self.tick_dt)
        self.world.ctrl[:, self.arm_u] = command
        k = self.cfg.mission
        self.world.ctrl[:, self.grip_u] = torch.where(self.closed, k.grip_closed, k.grip_open)[:, None]

    def after_tick(self):
        if self.last_tick:  # 닿음은 걸음마다 한 번만 본다
            bad = self.hand_on_item.read() | self.finger_on_floor.read()
            self.touched = bad & (self.phase == APPROACH)

    def update(self):
        q = self.world.qpos
        self.joints = q[:, self.arm_q]
        self.tip = forward(self.joints)
        world, at = torch.arange(self.num_envs, device=self.device), self.item_q[self.kind]
        base = q[:, self.base_q : self.base_q + 7]
        yaw = 2 * torch.atan2(base[:, 6], base[:, 3])
        off = torch.stack([q[world, at + j] - base[:, j] for j in range(3)], 1)
        c, s = torch.cos(yaw), torch.sin(yaw)
        self.item = torch.stack([c * off[:, 0] + s * off[:, 1], -s * off[:, 0] + c * off[:, 1], off[:, 2] - 0.010], 1)
        fresh = self.steps == 0
        self.start_item = torch.where(fresh[:, None], self.item, self.start_item)
        distance = (self.true_grasp + self.item - self.start_item - self.tip[:, :3]).norm(dim=1)
        pushed = (self.item - self.start_item)[:, :2].norm(dim=1)
        going = (self.phase == APPROACH) & ~fresh
        self.closer = torch.where(going, self.distance - distance, 0.0)
        self.push = torch.where(going, (pushed - self.pushed).clamp(min=0), 0.0)
        self.distance, self.pushed = distance, pushed
        self.done = (self.phase == CARRY) & (self.clock >= self.carry_steps)
        rise = (self.item - self.start_item)[:, 2]
        self.lifted = (rise > 0.05) & ((self.item - self.tip[:, :3]).norm(dim=1) < 0.10)  # 주행 자세의 손끝은 바닥에서 10 cm 넘게 떠 있다
