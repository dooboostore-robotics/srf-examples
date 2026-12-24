"""RlNavCommand — 판마다 줄 장면: 시작 · 목표 · 상자 · 계획기가 낸 길 (world/export_world 가 미리 뽑아 둔 것)."""
from pathlib import Path

import numpy as np
import torch
from srf_gym.commands.base_command import BaseCommand

BOXES = 3


def rotate(points, yaw):
    """points (…, 2) 를 yaw 만큼 돌린다. yaw 는 앞쪽 차원에 맞춘다."""
    c, s = torch.cos(yaw), torch.sin(yaw)
    return torch.stack([c * points[..., 0] - s * points[..., 1], s * points[..., 0] + c * points[..., 1]], -1)


class RlNavCommand(BaseCommand):

    def __init__(self, cfg, path, spacing, half_width, device):
        self.cfg = cfg
        rows, ways, self.ways = [], [], []  # self.ways: 고치기 전의 길 (계획기가 준 점들)
        for line in Path(path).read_text().splitlines():
            v = [float(x) for x in line.split()]
            rows.append(v[:17])
            way = np.array(v[18:]).reshape(-1, 2)
            way = np.concatenate([[v[1:3]], way[1:-1], [v[4:6]]])  # 칸 가운데 대신 진짜 시작 · 목표로 끝낸다
            along = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(way, axis=0), axis=1))])
            self.ways.append(way)
            marks = np.append(np.arange(0.0, along[-1] - spacing / 2, spacing), along[-1])
            ways.append(np.stack([np.interp(marks, along, way[:, k]) for k in (0, 1)], 1))
        longest = max(map(len, ways))
        rows = torch.tensor(rows, device=device)
        self.count = len(rows)
        self.seed, self.start, self.goal = rows[:, 0].long(), rows[:, 1:4], rows[:, 4:7]
        self.boxes = rows[:, 8:17].reshape(-1, BOXES, 3)
        self.last = torch.tensor([len(w) - 1 for w in ways], device=device)
        self.path = torch.tensor(np.stack([np.pad(w, ((0, longest - len(w)), (0, 0)), "edge") for w in ways]), dtype=torch.float, device=device)
        # 상자가 길을 막은 장면: 길에서 상자까지가 로봇 반폭보다 가깝다 (길만 따라가면 닿는다)
        gap = rotate(self.path[:, :, None] - self.boxes[:, None, :, :2], -self.boxes[:, None, :, 2]).abs() - torch.tensor([0.1025, 0.035], device=device)
        self.blocked = gap.clamp(min=0).norm(dim=3).amin((1, 2)) < half_width

    def weigh(self, clearance):
        """clearance: 장면마다 출발 자리의 틈. 이것으로 배울 때 고를 갈래를 나눈다: 길이 막힘 · 좁은 데서 출발 · 나머지."""
        tight, c = clearance < self.cfg.tight_start, self.cfg
        self.kinds = torch.stack([self.blocked, tight, ~(self.blocked | tight)]).float()
        self.share = torch.tensor([c.blocked_scenes, c.tight_scenes, 1 - c.blocked_scenes - c.tight_scenes], device=clearance.device)

    def sample(self, k, generator):
        """장면 번호 (k,): 갈래를 몫대로, 그 갈래의 장면들에서 고르게."""
        kind = torch.multinomial(self.share.expand(k, -1), 1, generator=generator)[:, 0]
        return torch.multinomial(self.kinds[kind], 1, generator=generator)[:, 0]
