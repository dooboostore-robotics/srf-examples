"""LineRecording — 벨트 줄이 적은 것 (simulator --record) 을 읽어, 한 팔이 손을 닫을 때마다 한 판으로 자른다."""
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

CYLINDER, BOX = 5, 6  # mjGEOM_*
OPEN = 0.044


@dataclass
class Attempt:
    """한 번 뻗은 것. rows[begin:end) — 팔이 떠날 때부터 들렸는지 (못 들었는지) 알 때까지."""
    arm: str       # 모터 이름의 앞머리 (r2_robot/openarm_right_ …)
    item: int      # 나온 차례
    begin: int
    close: int     # 손가락을 닫기 시작한 줄
    end: int
    lifted: bool


class LineRecording:
    def __init__(self, path):
        """path: 확장자를 뺀 이름"""
        self.path = Path(path)
        self.head = json.loads(Path(f"{path}.json").read_text(encoding="utf-8"))
        self.motors, self.items = self.head["motors"], self.head["items"]
        slots, values = int(self.head["item_slots"]), int(self.head["item_values"])
        width = 1 + 3 * len(self.motors) + slots * values
        raw = np.fromfile(f"{path}.bin", np.float32)
        raw = raw[: len(raw) // width * width].reshape(-1, width)
        self.time, self.motor = raw[:, 0], raw[:, 1 : 1 + 3 * len(self.motors)].reshape(len(raw), -1, 3)  # 자리 · 빠르기 · 받은 목표
        self.slots = raw[:, 1 + 3 * len(self.motors) :].reshape(len(raw), slots, values)
        self.dt = float(np.median(np.diff(self.time)))

    @property
    def arms(self):
        return sorted({name.rsplit("joint", 1)[0] for name in self.motors if "finger" not in name})

    def joints(self, arm):
        """일곱 관절과 두 손가락의 칸"""
        return [self.motors.index(f"{arm}joint{i}") for i in range(1, 8)] + [self.motors.index(f"{arm}finger_joint{i}") for i in (1, 2)]

    def item(self, index):
        """(줄, 7): 자리와 방향 (w x y z). 없던 때는 nan"""
        hit = self.slots[:, :, 0] == index
        out = np.full((len(self.time), 7), np.nan, np.float32)
        rows, slots = np.nonzero(hit)
        out[rows] = self.slots[rows, slots, 1:]
        return out

    def middle(self, index):
        """물건의 가운데 (줄, 3): 적힌 자리는 밑면의 가운데다"""
        pose = self.item(index)
        w, x, y, z = pose[:, 3:].T
        up = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], 1)
        return pose[:, :3] + up * self.height(index) / 2

    def height(self, index):
        shapes = self.items[index]["shapes"]
        half = [shape["size"][1] if shape["type"] == CYLINDER else shape["size"][2] for shape in shapes]
        return max(shape["at"][2] + h for shape, h in zip(shapes, half)) - min(shape["at"][2] - h for shape, h in zip(shapes, half))

    def attempts(self, arm, tip, rest=0.002, longest=6.0):
        """tip: 관절 (줄, 7) → 손끝의 월드 자리 (줄, 3). rest: 이보다 느리게 (rad/s) 명령이 가면 서 있는 것. longest: 닫기 앞으로 이 (s) 보다 길게는 안 자른다."""
        columns = self.joints(arm)
        told, finger = self.motor[:, columns[:7], 2], self.motor[:, columns[7], 2]
        closing = np.nonzero((finger[:-1] >= OPEN - 1e-4) & (finger[1:] < OPEN - 1e-4))[0]
        moving = np.r_[False, np.abs(np.diff(told, axis=0)).max(1) / self.dt > rest]
        opened, out = np.nonzero((finger[:-1] < OPEN - 1e-4) & (finger[1:] >= OPEN - 1e-4))[0], []
        for close in closing:
            before = opened[opened < close]
            first = before[-1] if len(before) else 0
            begin = first + int(np.argmax(moving[first:close]))  # 앞 물건을 놓은 뒤 처음 떠난 때. 물건 위에서 기다리는 동안은 서 있기도 한다
            begin = max(begin, close - round(longest / self.dt))
            at = tip(self.motor[close : close + 1, columns[:7], 0])[0]
            seen = [int(i) for i in self.slots[close, :, 0] if i >= 0 and int(i) < len(self.items) and "shapes" in self.items[int(i)]]
            if not seen:
                continue
            item = min(seen, key=lambda i: np.linalg.norm(self.middle(i)[close] - at))
            end = min(close + round(2.2 / self.dt), len(self.time) - 1)
            middle = self.middle(item)
            here = tip(self.motor[end : end + 1, columns[:7], 0])[0]
            lifted = bool(middle[end, 2] - middle[close, 2] > 0.08 and np.linalg.norm(middle[end] - here) < 0.12)
            out.append(Attempt(arm, item, int(begin), int(close), int(end), lifted))
        return out
