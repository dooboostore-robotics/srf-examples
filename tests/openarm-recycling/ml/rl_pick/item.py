"""ItemBody — 세상마다 크기 · 무게가 다른 물건 하나. MJCF 의 몸 하나를 두고 값만 바꾼다 (모델은 하나).

벨트 시뮬레이터와 같은 값이 되게 MuJoCo 가 모델을 만들 때 셈하는 것 (관성 · invweight0 · 손가락 접촉의 단단함) 을 여기서 다시 셈한다.
"""
import math

import mujoco
import numpy as np
import torch

HARDEST = 0.004  # s: srf-simulator physics.cpp 의 kHardest (손가락 접촉의 solref)


class ItemBody:
    fields = ("geom_size", "geom_rbound", "geom_aabb", "body_mass", "body_subtreemass", "body_inertia", "body_invweight0", "dof_invweight0", "body_gravcomp", "pair_solimp", "pair_friction")

    def __init__(self, world, name, grip_stiffness):
        model = world.model
        self.world, self.stiffness = world, grip_stiffness
        self.body, self.geom = model.body(name).id, model.geom(name).id
        self.q, self.v = int(model.joint(name).qposadr[0]), int(model.joint(name).dofadr[0])
        self.box = model.geom_type[self.geom] == mujoco.mjtGeom.mjGEOM_BOX
        pairs = [(i, {int(model.pair_geom1[i]), int(model.pair_geom2[i])} - {self.geom}) for i in range(model.npair) if self.geom in (model.pair_geom1[i], model.pair_geom2[i])]
        self.pairs = [i for i, _ in pairs]
        self.others = torch.tensor([float(model.body_invweight0[model.geom_bodyid[other.pop()], 0]) for _, other in pairs], device=world.device)  # 손가락의 몸

    def shape(self, mask, half, mass, friction):
        """half (세상, 3): 원기둥은 (반지름, 반지름, 반높이), 상자는 반폭 셋. mass · friction (세상,)."""
        field = lambda name: self.world.field(name)
        x, y, z = half.unbind(1)
        if self.box:
            inertia = torch.stack([y * y + z * z, x * x + z * z, x * x + y * y], 1) * (mass / 3)[:, None]
            size, bound = half, half.norm(dim=1)
        else:
            across = x * x / 4 + z * z / 3
            inertia = torch.stack([across, across, x * x / 2], 1) * mass[:, None]
            size, bound = torch.stack([x, z, 0 * x], 1), torch.hypot(x, z)
        turning = (1 / inertia).mean(1)
        field("geom_size")[mask, self.geom] = size[mask]
        field("geom_rbound")[mask, self.geom] = bound[mask]
        field("geom_aabb")[mask, self.geom] = torch.stack([torch.zeros_like(half), half], 1).view(-1, *field("geom_aabb").shape[2:])[mask]
        field("body_mass")[mask, self.body] = field("body_subtreemass")[mask, self.body] = mass[mask]
        field("body_inertia")[mask, self.body] = inertia[mask]
        field("body_invweight0")[mask, self.body] = torch.stack([1 / mass, turning], 1)[mask]
        field("dof_invweight0")[mask, self.v : self.v + 6] = torch.stack([1 / mass] * 3 + [turning] * 3, 1)[mask]
        # 닿는 점 하나를 용수철로 (physics.cpp 의 stiffen 과 같은 식)
        give = self.others + (1 / mass)[:, None]
        hard = (1 - 1 / (give * self.stiffness * HARDEST ** 2)).clamp(mujoco.mjMINIMP, mujoco.mjMAXIMP)
        for column, pair in enumerate(self.pairs):
            field("pair_solimp")[mask, pair, 0] = field("pair_solimp")[mask, pair, 1] = hard[mask, column]
            field("pair_friction")[mask, pair, 0] = field("pair_friction")[mask, pair, 1] = friction[mask]

    def weigh(self, mask, falls):
        """falls: 참이면 무게가 있다. 안 쓰는 물건은 떠 있다."""
        self.world.field("body_gravcomp")[mask, self.body] = (~falls).float()[mask]
