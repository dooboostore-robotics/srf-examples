"""RlReachEnv — 손끝을 목표 자리와 숙인 각으로 보낸다. 목표는 한 판에 두 번 바뀐다.

정책이 보는 값 (C++ 의 reach_observation 이 똑같이 만든다). 자리는 모두 base_link 기준:
  joint_position    잰 joint1 … joint4 (rad)
  tip_to_target     목표 − 지금 손끝 (잰 관절에서 셈한 end_effector_link)
  pitch_error       목표의 숙인 각 − 지금 숙인 각 (rad)
  previous_action   바로 앞 정책 출력 (rad/s). 처음은 0
행동:
  joint_velocity    관절 목표를 옮기는 속도 (rad/s). 100 Hz 로 더하고, 잰 관절 ± max_lead · 관절 한도로 자르고,
                    손끝이 min_tip_z 아래로 더 가는 목표면 버린다
"""
import math
from pathlib import Path

import numpy as np
import torch
from srf_gym import common_terms
from srf_gym.control import VelocityProfile
from srf_gym.envs.base_env import BaseEnv
from srf_gym.sensors import ContactSensor
from srf_gym.terms import ActionTerm, EventTerm, ObservationTerm

from .reward import reward_terms

ARM = ("joint1", "joint2", "joint3", "joint4")
SHOULDER_X, SHOULDER_Z = 0.012, 0.0885  # joint2 축 (base_link). URDF 와 같은지는 samples.json 을 C++ 이 URDF 로 다시 셈해 본다 (tests/)
UPPER, FORE, HAND = (0.024, 0.128), 0.124, 0.126  # link3 → link4 · link4 → link5 · link5 → 손끝


def forward(q):
    """관절 넷 → 손끝 (x, y, z, 숙임), base_link."""
    a, b, c = q[..., 1], q[..., 1] + q[..., 2], q[..., 1] + q[..., 2] + q[..., 3]
    r = UPPER[0] * torch.cos(a) + UPPER[1] * torch.sin(a) + FORE * torch.cos(b) + HAND * torch.cos(c)
    z = SHOULDER_Z - UPPER[0] * torch.sin(a) + UPPER[1] * torch.cos(a) - FORE * torch.sin(b) - HAND * torch.sin(c)
    return torch.stack([SHOULDER_X + r * torch.cos(q[..., 0]), r * torch.sin(q[..., 0]), z, c], -1)


def inverse(tip):
    """손끝 (x, y, z, 숙임) → 관절 넷 (팔꿈치 위). 닿는 곳이라고 믿는다."""
    x, y, z, pitch = tip.unbind(-1)
    a, e0 = math.hypot(*UPPER), math.atan2(UPPER[1], UPPER[0])
    wx = torch.hypot(y, x - SHOULDER_X) - HAND * torch.cos(pitch)
    wz = z - SHOULDER_Z + HAND * torch.sin(pitch)
    gamma = torch.acos(((wx * wx + wz * wz - a * a - FORE * FORE) / (2 * a * FORE)).clamp(-1, 1))
    alpha = torch.atan2(wz, wx) + torch.atan2(FORE * torch.sin(gamma), a + FORE * torch.cos(gamma))
    q2, q3 = e0 - alpha, gamma - e0
    return torch.stack([torch.atan2(y, x - SHOULDER_X), q2, q3, pitch - q2 - q3], -1)


class RlReachEnv(BaseEnv):
    folder = Path(__file__).resolve().parent

    def __init__(self, cfg):
        super().__init__(cfg)
        m, device, n = self.world.model, self.device, self.num_envs
        names = {m.joint(j).name.split("/")[-1]: j for j in range(m.njnt)}  # 이름 앞에 몸의 이름이 붙는다
        joints = [m.joint(names[name]) for name in ARM]
        self.arm_q, self.arm_v = ([int(j.qposadr[0]) for j in joints], [int(j.dofadr[0]) for j in joints])
        drives = {int(m.actuator_trnid[a, 0]): a for a in range(m.nu)}
        self.arm_u = [drives[names[name]] for name in ARM]
        self.lower, self.upper = torch.tensor(np.array([j.range for j in joints]).T, dtype=torch.float, device=device)
        moving = np.array([m.body_weldid[b] != 0 and m.body_rootid[b] == m.body_rootid[m.jnt_bodyid[names["joint1"]]] for b in range(m.nbody)])
        solid = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
        mask = lambda v: torch.from_numpy(v).to(device)
        self.on_bench = ContactSensor(self.world, mask(moving[m.geom_bodyid] & solid), mask((m.body_weldid[m.geom_bodyid] == 0) & solid))

        zeros = lambda *shape, **kw: torch.zeros(n, *shape, device=device, **kw)
        self.wanted, self.target = zeros(4), zeros(4)  # 관절 목표 · 손끝 목표 (x, y, z, 숙임)
        self.joints, self.tip = zeros(4), zeros(4)
        self.distance, self.pitch_error, self.touched = zeros(), zeros(), zeros(dtype=torch.bool)
        self.motor = VelocityProfile(zeros(4), *cfg.robot.motor)
        self.period = round(cfg.command.period * self.rate_hz)

        speed = cfg.action.speed
        self.set_terms(
            actions=[ActionTerm("joint_velocity", "rad/s", -speed, speed, 4)],
            observations={
                "policy": [  # 이름 · 차례 · 크기 · 단위 = engine/policy/policy_folder.cpp 의 reach_spec()
                    common_terms.joint_position(self.arm_q),
                    ObservationTerm("tip_to_target", 3, "m", lambda e: (e.target - e.tip)[:, :3]),
                    ObservationTerm("pitch_error", 1, "rad", lambda e: (e.target - e.tip)[:, 3:]),
                    common_terms.previous_action(4),
                ],
                "critic": [  # critic 만 더 본다
                    common_terms.joint_velocity(self.arm_v),
                    ObservationTerm("lead", 4, "rad", lambda e: e.wanted - e.joints),
                    ObservationTerm("clock", 1, "s", lambda e: (e.steps % e.period)[:, None] * e.dt),
                ],
            },
            rewards=reward_terms(cfg.rewards),
            terminations=[common_terms.time_out()],
            events=[EventTerm("arm", RlReachEnv.place)],
        )

    def raw(self, world):
        """지금 관측을 만든 원본값 (세상 하나)."""
        x, y, z, pitch = self.target[world].tolist()
        return {"joint_states": dict(zip(ARM, self.joints[world].tolist())), "target": {"x": x, "y": y, "z": z, "pitch": pitch}, "previous_action": self.action[world].tolist()}

    def sample(self):
        """닿는 관절 (세상, 4): 여럿 뽑아 손끝이 작업대 위, 밑동 밖인 첫째."""
        c = self.cfg.command
        low, high = torch.tensor(c.joints_low, device=self.device), torch.tensor(c.joints_high, device=self.device)
        many = low + (high - low) * self.uniform(0, 1, 32, 4)
        tip = forward(many)
        good = (tip[..., 2] > c.min_z) & (torch.hypot(tip[..., 0] - SHOULDER_X, tip[..., 1]) > c.min_reach)
        return many[torch.arange(self.num_envs, device=self.device), good.float().argmax(1)]

    def place(self, mask):
        start, goal = self.sample(), forward(self.sample())
        qpos = self.qpos0.repeat(self.num_envs, 1)
        qpos[:, self.arm_q] = start
        self.world.set_state(mask, qpos, torch.zeros_like(self.world.qvel))
        self.world.ctrl[mask] = 0.0
        self.motor.reset(start, mask)
        self.wanted[mask], self.target[mask] = start[mask], goal[mask]

    def step(self, raw):
        change = (self.steps > 0) & (self.steps % self.period == 0)
        if change.any():
            self.target = torch.where(change[:, None], forward(self.sample()), self.target)
        return super().step(raw)

    def apply_action(self, tick):
        a, now = self.cfg.action, self.world.qpos[:, self.arm_q]
        want = self.wanted + self.action * self.tick_dt
        want = torch.minimum(torch.maximum(want, now - a.max_lead), now + a.max_lead).clamp(self.lower, self.upper)
        fine = forward(want)[:, 2] >= forward(self.wanted)[:, 2].clamp(max=a.min_tip_z)
        self.wanted = torch.where(fine[:, None], want, self.wanted)
        self.world.ctrl[:, self.arm_u] = self.motor.step(self.wanted, self.tick_dt)

    def update(self):
        self.joints = self.world.qpos[:, self.arm_q]
        self.tip = forward(self.joints)
        off = self.target - self.tip
        self.distance, self.pitch_error = off[:, :3].norm(dim=1), off[:, 3]
        self.touched = self.on_bench.read()
