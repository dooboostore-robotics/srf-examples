"""PickItems — 벨트에 나오는 물건들 (world/out/items.txt: 벨트 줄의 물건 가게가 뽑은 크기 · 무게) 에서 세상마다 하나. 둥근 것과 네모난 것, 몸 둘을 두고 안 쓰는 쪽은 띄워 둔다."""
from pathlib import Path

import torch

from .item import ItemBody
from .kinematics import matrix

ROUND, BOX = "round", "box"


class PickItems:
    def __init__(self, world, cfg, table):
        """table: 한 줄에 종류 · 이름 · 모양 · 반폭 셋 (제 축, z 가 키) · 무게"""
        device = self.device = world.device
        self.world, self.cfg = world, cfg
        self.bodies = [ItemBody(world, "item_round", cfg.grip_stiffness), ItemBody(world, "item_box", cfg.grip_stiffness)]
        rows = [line.split() for line in Path(table).read_text().splitlines()]
        rows = [row for row in rows if (not cfg.kinds or row[0] in cfg.kinds) and (not cfg.variants or row[1] in cfg.variants)]
        self.kinds = sorted({row[0] for row in rows})
        half = torch.tensor([[float(v) for v in row[3:6]] for row in rows], device=device)
        # 놓인 채로 옆에서 쥘 수 있는 폭: 선 것은 x · y, 누운 것은 (넓은 면으로 누우니) z 와 x · y 의 큰 쪽
        boxy = torch.tensor([row[2] == BOX for row in rows], device=device)
        lying = torch.minimum(half[:, 2], torch.where(boxy, half[:, :2].amax(1), half[:, 0]))
        fits = torch.stack([half[:, :2].amin(1), lying], 1) <= cfg.widest / 2
        flat = torch.stack([half[:, 2], half[:, :2].amin(1)], 1) * 2 < cfg.thinnest
        self.poses = (fits & ~flat).nonzero()  # (줄, 0 선 것 · 1 누운 것)
        self.table = {"half": half, "mass": torch.tensor([float(row[6]) for row in rows], device=device), "boxy": boxy, "kind": torch.tensor([self.kinds.index(row[0]) for row in rows], device=device)}
        n, rows_each = world.num_envs, torch.arange(world.num_envs, device=device)
        self.rows = rows_each
        self.half, self.mass, self.friction = torch.zeros(n, 3, device=device), torch.zeros(n, device=device), torch.zeros(n, device=device)
        self.boxy, self.standing, self.kind = torch.zeros(n, dtype=torch.bool, device=device), torch.zeros(n, dtype=torch.bool, device=device), torch.zeros(n, dtype=torch.long, device=device)

    @property
    def geoms(self):
        return [body.geom for body in self.bodies]

    def draw(self, mask, random):
        """mask 의 세상에 새 물건을. 돌려주는 것은 없다: 값은 이 안에"""
        n = len(self.rows)
        uniform = lambda span: span[0] + (span[1] - span[0]) * torch.rand(n, generator=random, device=self.device)
        # 선 것과 누운 것을 먼저 고르고, 그렇게 놓일 수 있는 줄에서 고르게
        upright = torch.rand(n, generator=random, device=self.device) < self.cfg.standing
        pick = torch.where(upright, self._any(0, random), self._any(1, random))
        for value, new in ((self.half, self.table["half"][pick]), (self.mass, self.table["mass"][pick]), (self.boxy, self.table["boxy"][pick]), (self.kind, self.table["kind"][pick]), (self.standing, upright), (self.friction, uniform(self.cfg.friction))):
            value[mask] = new[mask]
        for body, mine in zip(self.bodies, (~self.boxy, self.boxy)):
            body.shape(mask, self.half, self.mass, self.friction)
            body.weigh(mask, mine)

    def _any(self, pose, random):
        rows = self.poses[self.poses[:, 1] == pose, 0]
        return rows[torch.randint(len(rows), (len(self.rows),), generator=random, device=self.device)]

    def resting(self, yaw):
        """벨트에 놓인 모습 (로봇 좌표): 가운데의 높이, 방향 (w x y z), 누운 것의 긴 축"""
        x, y, z = self.half.unbind(1)
        c, s, r = torch.cos(yaw / 2), torch.sin(yaw / 2), 0.5 ** 0.5
        lying = torch.stack([c * r, -s * r, c * r, s * r], 1)  # z 가 옆으로, x 가 아래로
        w, i, j, k = lying.unbind(1)
        turned = torch.stack([w - k, i + j, j - i, k + w], 1) * r  # 제 z 로 반의 반 바퀴 더: y 가 아래로
        lying = torch.where((y < x)[:, None], turned, lying)
        height = torch.where(self.standing, z, torch.minimum(x, y))
        return height, torch.where(self.standing[:, None], torch.stack([c, 0 * c, 0 * c, s], 1), lying), torch.stack([torch.cos(yaw), torch.sin(yaw)], 1)

    def reach_across(self, yaw):
        """벨트의 폭으로 차지하는 반폭"""
        x, y, z = self.half.unbind(1)
        c, s = torch.cos(yaw).abs(), torch.sin(yaw).abs()
        lying = z * c + torch.maximum(x, y) * s
        return torch.where(self.standing, torch.where(self.boxy, x * c + y * s, x), lying)

    def put(self, qpos, qvel, at, quat, velocity, spin):
        """월드의 자리 · 방향 · 빠르기 (도는 것은 물건 좌표). 안 쓰는 몸은 qpos 에 있던 대로"""
        for body, mine in zip(self.bodies, (~self.boxy, self.boxy)):
            qpos[mine, body.q : body.q + 7] = torch.cat([at, quat], 1)[mine]
            qvel[mine, body.v : body.v + 6] = torch.cat([velocity, spin], 1)[mine]

    def pose(self):
        """월드의 자리 (N, 3) · 회전 행렬"""
        a, b = (self.world.qpos[:, body.q : body.q + 7] for body in self.bodies)
        pose = torch.where(self.boxy[:, None], b, a)
        return pose[:, :3], matrix(pose[:, 3:])

    def velocity(self):
        """월드의 빠르기 · 도는 빠르기 (물건 좌표)"""
        a, b = (self.world.qvel[:, body.v : body.v + 6] for body in self.bodies)
        both = torch.where(self.boxy[:, None], b, a)
        return both[:, :3], both[:, 3:]
