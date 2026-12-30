"""ScanSet · ScanBody — 스캔한 진짜 물건: 볼록한 조각 (메시) 몇으로 부딪친다. 몸 하나에 조각 자리를 두고 세상마다 메시를 갈아 끼운다.

폴더에 items.yaml 과 <이름>/piece_N.obj (m, z 가 위, 원점은 감싸는 상자의 가운데). GPU 세상만: 빈 자리 (-1) 를 CPU 의 MuJoCo 는 모른다.
"""
from pathlib import Path

import mujoco
import numpy as np
import torch
import yaml

from .item import ItemBody

NAME, FINGERS = "item_scan", ("robot/openarm_left_right_finger_collision", "robot/openarm_left_left_finger_collision")


class ScanSet:
    def __init__(self, folder, split):
        listed = yaml.safe_load((Path(folder) / "items.yaml").read_text())
        self.items = {name: item for name, item in listed.items() if item["split"] == split}
        self.files = [[str((Path(folder) / name / f"piece_{k}.obj").resolve()) for k in range(item["pieces"])] for name, item in self.items.items()]
        self.slots = max(map(len, self.files))

    @staticmethod
    def mesh(item, piece):
        return f"scan_{item}_{piece}"

    def add_to(self, spec):
        """세상에 메시를 모두 싣고, 조각 자리를 가진 몸 하나와 손가락의 짝을 더한다"""
        for i, files in enumerate(self.files):
            for k, file in enumerate(files):
                spec.add_mesh(name=self.mesh(i, k), file=file)
        body = spec.worldbody.add_body(name=NAME, pos=[-3, 3, 1], gravcomp=1, mass=0.05, inertia=[1e-4] * 3, ipos=[0, 0, 0], iquat=[1, 0, 0, 0], explicitinertial=True)
        body.add_freejoint(name=NAME)
        for slot in range(self.slots):
            body.add_geom(name=f"{NAME}_{slot}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=self.mesh(0, 0), conaffinity=3)
            for finger in FINGERS:
                spec.add_pair(name=f"{NAME}_{slot}_{finger}", geomname1=finger, geomname2=f"{NAME}_{slot}", solref=[0.004, 1])

    def rows(self):
        """PickItems 의 표와 같은 줄: 종류 · 이름 · 모양 · 반폭 셋 · 무게"""
        return [[item["kind"], name, "round" if self._round(files, item["size"]) else "box", *np.array(item["size"]) / 2, item["mass"]] for (name, item), files in zip(self.items.items(), self.files)]

    @staticmethod
    def _round(files, size):
        """위에서 본 것이 원이다: 모서리가 감싸는 네모의 구석까지 안 간다"""
        points = np.array([line.split()[1:3] for file in files for line in Path(file).read_text().splitlines() if line.startswith("v ")], float)
        return np.linalg.norm(points / (np.array(size[:2]) / 2), axis=1).max() < 1.08 and abs(size[0] / size[1] - 1) < 0.05


class ScanBody(ItemBody):
    fields = ("geom_dataid", "geom_pos", "geom_quat")  # ItemBody 의 것에 더해

    def __init__(self, world, scans, grip_stiffness):
        super().__init__(world, NAME, grip_stiffness)
        model, spec = world.model, mujoco.MjSpec()
        body = spec.worldbody.add_body()
        names = [(i, k) for i, files in enumerate(scans.files) for k in range(len(files))]
        for i, k in names:  # 조각의 자리 · 크기는 MuJoCo 가 셈한 것을 그대로
            spec.add_mesh(name=scans.mesh(i, k), file=scans.files[i][k])
            body.add_geom(name=scans.mesh(i, k), type=mujoco.mjtGeom.mjGEOM_MESH, meshname=scans.mesh(i, k))
        made = spec.compile()
        place = lambda values: torch.tensor(np.array(values), dtype=torch.float, device=world.device)
        table = lambda size: torch.zeros(len(scans.files), len(self.geoms), *size, device=world.device)
        self.mesh = torch.full((len(scans.files), len(self.geoms)), -1, dtype=torch.int32, device=world.device)
        self.parts = {"geom_pos": table((3,)), "geom_quat": table((4,)), "geom_size": table((3,)), "geom_rbound": table(()), "geom_aabb": table((6,))}
        self.parts["geom_quat"][..., 0] = 1
        for i, k in names:
            geom = made.geom(scans.mesh(i, k)).id
            self.mesh[i, k] = model.mesh(scans.mesh(i, k)).id
            for name, values in self.parts.items():
                values[i, k] = place(getattr(made, name)[geom])
        # 광선은 빈 자리 (-1) 를 모른다: 보는 동안만 첫 조각을 겹쳐 둔다
        gone = self.mesh < 0
        self.shown = torch.where(gone, self.mesh[:, :1], self.mesh)
        for name in ("geom_pos", "geom_quat"):
            self.parts[name] = torch.where(gone[:, :, None], self.parts[name][:, :1], self.parts[name])

    def show(self, which, on):
        """which (세상,): 몇째 물건 (-1 이면 안 쓴다). on: 광선이 보는 동안 True"""
        self.world.field("geom_dataid")[:, self.geoms] = (self.shown if on else self.mesh)[which.clamp(min=0)]

    def form(self, mask, which):
        """which (세상,): 몇째 물건"""
        rows = mask.nonzero()[:, 0]
        for column, geom in enumerate(self.geoms):
            self.world.field("geom_dataid")[rows, geom] = self.mesh[which[rows], column]
            for name, values in self.parts.items():
                field = self.world.field(name)
                field[rows, geom] = values[which[rows], column].view(-1, *field.shape[2:])
