"""RestingItem — 벨트에 놓인 물건들 (세상마다 하나): 어떻게 놓이나, 얼마나 자리를 차지하나. 로봇 좌표 (x 는 벨트의 폭, y 는 벨트를 따라)."""
from dataclasses import dataclass

import torch


@dataclass
class RestingItem:
    half: torch.Tensor      # (N, 3) 반폭 셋 (제 축, z 가 키). 원기둥은 (반지름, 반지름, 반높이)
    boxy: torch.Tensor      # (N,) 상자다
    standing: torch.Tensor  # (N,) 서 있다. 아니면 누웠다

    @property
    def rolls(self):
        return ~self.standing & ~self.boxy

    def resting(self, yaw):
        """가운데의 높이, 방향 (w x y z), 누운 것의 긴 축"""
        x, y, z = self.half.unbind(1)
        c, s, r = torch.cos(yaw / 2), torch.sin(yaw / 2), 0.5 ** 0.5
        lying = torch.stack([c * r, -s * r, c * r, s * r], 1)  # z 가 옆으로, x 가 아래로
        w, i, j, k = lying.unbind(1)
        turned = torch.stack([w - k, i + j, j - i, k + w], 1) * r  # 제 z 로 반의 반 바퀴 더: y 가 아래로
        lying = torch.where((y < x)[:, None], turned, lying)
        height = torch.where(self.standing, z, torch.minimum(x, y))
        return height, torch.where(self.standing[:, None], torch.stack([c, 0 * c, 0 * c, s], 1), lying), torch.stack([torch.cos(yaw), torch.sin(yaw)], 1)

    def closing(self):
        """가운데의 높이와, yaw 에서 좁은 쪽 (손이 닫을 축) 까지의 각: 0 또는 90 도"""
        x, y, z = self.half.unbind(1)
        height = torch.where(self.standing, z, torch.minimum(x, y))
        across = torch.where(self.standing, y < x, torch.maximum(x, y) < z)  # 선 것은 x · y, 누운 것은 긴 축 · 그 옆
        return height, across * (torch.pi / 2)

    def oblong(self):
        """한쪽으로만 손에 들어가는 긴 상자: 손을 그쪽으로 돌려야 한다"""
        x, y, z = self.half.unbind(1)
        middle, _ = self.closing()
        wide, long = torch.where(self.standing, torch.minimum(x, y), torch.minimum(torch.maximum(x, y), z)), torch.where(self.standing, torch.maximum(x, y), torch.maximum(torch.maximum(x, y), z))
        return self.boxy & (wide < 0.035) & (long > 0.045) & (middle > 0.008)

    def extent(self, yaw):
        """(N, 2): 벨트의 폭으로 · 벨트를 따라 차지하는 반폭"""
        x, y, z = self.half.unbind(1)
        c, s = torch.cos(yaw).abs(), torch.sin(yaw).abs()
        long, wide = torch.where(self.standing, x, z), torch.where(self.standing, y, torch.maximum(x, y))
        round_ = (self.standing & ~self.boxy)[:, None]
        return torch.where(round_, self.half[:, :1], torch.stack([long * c + wide * s, long * s + wide * c], 1))
