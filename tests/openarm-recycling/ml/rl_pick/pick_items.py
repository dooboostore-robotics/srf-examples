"""PickItems — 벨트에 나오는 물건들 (world/out/items.txt: 벨트 줄의 물건 가게가 뽑은 크기 · 무게) 에서 세상마다 집을 것 하나.
둥근 것과 네모난 것, 몸 둘을 두고 안 쓰는 쪽은 띄워 두거나, 집을 것 옆에 같이 흘러오는 물건으로 쓴다. 스캔한 물건 (scan.py) 을 섞으면 몸이 하나 더 있다."""
from pathlib import Path

import torch

from .item import ItemBody
from .kinematics import matrix
from .resting_item import RestingItem
from .scan import ScanBody

ROUND, BOX = "round", "box"


class PickItems:
    def __init__(self, world, cfg, table, scans=None):
        """scans: 섞을 ScanSet. table: 한 줄에 종류 · 이름 · 모양 · 반폭 셋 (제 축, z 가 키) · 무게"""
        device = self.device = world.device
        self.world, self.cfg = world, cfg
        self.bodies = [ItemBody(world, "item_round", cfg.grip_stiffness), ItemBody(world, "item_box", cfg.grip_stiffness)]
        rows = [line.split() for line in Path(table).read_text().splitlines()]
        rows = [row for row in rows if (not cfg.kinds or row[0] in cfg.kinds) and (not cfg.variants or row[1] in cfg.variants)]
        scanned = len(rows)
        if scans is not None:
            self.bodies.append(ScanBody(world, scans, cfg.grip_stiffness))
            rows += scans.rows()
        self.kinds = sorted({row[0] for row in rows})
        half = torch.tensor([[float(v) for v in row[3:6]] for row in rows], device=device)
        # 놓인 채로 옆에서 쥘 수 있는 폭: 선 것은 x · y, 누운 것은 (넓은 면으로 누우니) z 와 x · y 의 큰 쪽
        boxy = torch.tensor([row[2] == BOX for row in rows], device=device)
        lying = torch.minimum(half[:, 2], torch.where(boxy, half[:, :2].amax(1), half[:, 0]))
        fits = torch.stack([half[:, :2].amin(1), lying], 1) <= cfg.widest / 2
        flat = torch.stack([half[:, 2], half[:, :2].amin(1)], 1) * 2 < cfg.thinnest
        poses = (fits & ~flat).nonzero()  # (줄, 0 선 것 · 1 누운 것)
        self.poses, self.scan_poses, self.scanned = poses[poses[:, 0] < scanned], poses[poses[:, 0] >= scanned], scanned
        self.names = [row[1] for row in rows[scanned:]]
        if unknown := set(cfg.scan_weak) - set(self.names if scans is not None else cfg.scan_weak):
            raise ValueError(f"scan_weak: 스캔한 물건에 없다: {sorted(unknown)}")
        self.scan_poses = torch.cat([self.scan_poses] + [self.scan_poses[self.scan_poses[:, 0] == scanned + self.names.index(name)] for name in cfg.scan_weak * 2 if scans is not None])
        self.table = {"half": half, "mass": torch.tensor([float(row[6]) for row in rows], device=device), "boxy": boxy, "kind": torch.tensor([self.kinds.index(row[0]) for row in rows], device=device)}
        n, rows_each = world.num_envs, torch.arange(world.num_envs, device=device)
        self.rows = rows_each
        self.half, self.mass, self.friction = torch.zeros(n, 3, device=device), torch.zeros(n, device=device), torch.zeros(n, device=device)
        self.boxy, self.standing, self.kind = torch.zeros(n, dtype=torch.bool, device=device), torch.zeros(n, dtype=torch.bool, device=device), torch.zeros(n, dtype=torch.long, device=device)

        self.scan = torch.full((n,), -1, device=device)  # 몇째 스캔한 물건, 아니면 -1
        self.beside = torch.zeros(n, dtype=torch.bool, device=device)  # 옆에 다른 물건이 있다
        self.other_half, self.other_mass, self.other_standing = torch.full((n, 3), 0.03, device=device), torch.full((n,), 0.02, device=device), torch.zeros(n, dtype=torch.bool, device=device)
        self.mixed = [bool((self.table["boxy"][self.poses[:, 0]] == value).any()) for value in (False, True)]  # 둥근 것 · 네모난 것이 있나

    @property
    def resting(self):
        return RestingItem(self.half, self.boxy, self.standing)

    @property
    def other(self):
        return RestingItem(self.other_half, ~self.boxy, self.other_standing)

    @property
    def geoms(self):
        return [geom for body in self.bodies for geom in body.geoms]

    def draw(self, mask, random):
        """mask 의 세상에 새 물건을. 돌려주는 것은 없다: 값은 이 안에"""
        n = len(self.rows)
        uniform = lambda span: span[0] + (span[1] - span[0]) * torch.rand(n, generator=random, device=self.device)
        # 선 것과 누운 것을 먼저 고르고, 그렇게 놓일 수 있는 줄에서 고르게
        upright = torch.rand(n, generator=random, device=self.device) < self.cfg.standing
        pick = torch.where(upright, self._any(self.poses, 0, random), self._any(self.poses, 1, random))
        if len(self.scan_poses):
            scan = torch.where(upright, self._any(self.scan_poses, 0, random), self._any(self.scan_poses, 1, random))
            pick = torch.where(torch.rand(n, generator=random, device=self.device) < self.cfg.scan_share, scan, pick)
        for value, new in ((self.half, self.table["half"][pick]), (self.mass, self.table["mass"][pick]), (self.boxy, self.table["boxy"][pick]), (self.kind, self.table["kind"][pick]), (self.standing, upright), (self.scan, torch.where(pick < self.scanned, -1, pick - self.scanned)), (self.friction, uniform(self.cfg.friction))):
            value[mask] = new[mask]
        if all(self.mixed):  # 옆의 것은 다른 모양이다: 몸이 하나씩뿐이라
            other = torch.where(self.boxy, self._shaped(False, random), self._shaped(True, random))
            beside, lies = torch.rand(n, generator=random, device=self.device) < self.cfg.beside, self.poses[other, 1] == 0
            for value, new in ((self.beside, beside), (self.other_half, self.table["half"][self.poses[other, 0]]), (self.other_mass, self.table["mass"][self.poses[other, 0]]), (self.other_standing, lies)):
                value[mask] = new[mask]
        for body, mine, other in zip(self.bodies, self.mine, self.others):
            half, mass = torch.where(mine[:, None], self.half, self.other_half), torch.where(mine, self.mass, self.other_mass)
            if isinstance(body, ScanBody):
                body.form(mask & mine, self.scan)
            else:
                body.form(mask, half)
            body.load(mask, half, torch.where(mine, self.boxy, ~self.boxy), mass, self.friction)
            body.weigh(mask, mine | other)

    @property
    def mine(self):
        """몸마다: 이 세상에서 집을 것인가"""
        scan = self.scan >= 0
        return [~self.boxy & ~scan, self.boxy & ~scan, scan]

    @property
    def others(self):
        """몸마다: 옆에 같이 흘러오는 것인가 (집을 것과 다른 모양)"""
        return [self.boxy & self.beside, ~self.boxy & self.beside, torch.zeros_like(self.beside)]

    def _any(self, poses, pose, random):
        rows = poses[poses[:, 1] == pose, 0]
        return rows[torch.randint(len(rows), (len(self.rows),), generator=random, device=self.device)]

    def _shaped(self, boxy, random):
        """그 모양의 (줄, 놓인 모습) 을 세상마다 하나: poses 의 칸"""
        places = (self.table["boxy"][self.poses[:, 0]] == boxy).nonzero()[:, 0]
        return places[torch.randint(len(places), (len(self.rows),), generator=random, device=self.device)]

    def put(self, qpos, qvel, at, quat, velocity, spin, other=False):
        """월드의 자리 · 방향 · 빠르기 (도는 것은 물건 좌표). other: 집을 것이 아니라 옆의 것을. 안 쓰는 몸은 qpos 에 있던 대로"""
        for body, mine in zip(self.bodies, self.others if other else self.mine):
            qpos[mine, body.q : body.q + 7] = torch.cat([at, quat], 1)[mine]
            qvel[mine, body.v : body.v + 6] = torch.cat([velocity, spin], 1)[mine]

    def pose(self):
        """월드의 자리 (N, 3) · 회전 행렬"""
        pose = self._of(self.world.qpos, "q", 7)
        return pose[:, :3], matrix(pose[:, 3:])

    def velocity(self):
        """월드의 빠르기 · 도는 빠르기 (물건 좌표)"""
        both = self._of(self.world.qvel, "v", 6)
        return both[:, :3], both[:, 3:]

    def _of(self, values, start, size):
        """집을 것의 값"""
        return sum(values[:, getattr(body, start) : getattr(body, start) + size] * mine[:, None] for body, mine in zip(self.bodies, self.mine))
