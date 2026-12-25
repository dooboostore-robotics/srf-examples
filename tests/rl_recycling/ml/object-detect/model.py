"""CenterNet 식 검출기: 물체의 가운데를 점으로 찾고 그 자리에서 크기 · 칸 안 자리 · 긴 축을 읽는다 (Zhou 2019, "Objects as Points"). 짜맞추는 칸 (anchor) 이 없다."""
import torch
import torch.nn as nn
import torch.nn.functional as F

STRIDE = 4


def conv(i, o, stride=1):
    return nn.Sequential(nn.Conv2d(i, o, 3, stride, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))


class Block(nn.Module):
    def __init__(self, c):
        super().__init__()
        self.a, self.b = conv(c, c), nn.Sequential(nn.Conv2d(c, c, 3, 1, 1, bias=False), nn.BatchNorm2d(c))

    def forward(self, x):
        return F.relu(x + self.b(self.a(x)))


class Net(nn.Module):
    def __init__(self, classes, channels, deep):
        super().__init__()
        c0, c1, c2, c3, c4 = channels
        self.stem = conv(3, c0, 2)
        self.e1 = nn.Sequential(conv(c0, c1, 2), Block(c1))
        self.e2 = nn.Sequential(conv(c1, c2, 2), Block(c2), Block(c2))
        self.e3 = nn.Sequential(conv(c2, c3, 2), Block(c3), Block(c3))
        self.e4 = nn.Sequential(conv(c3, c4, 2), *[Block(c4) for _ in range(deep)])
        self.side = nn.ModuleList(nn.Conv2d(c, 128, 1) for c in (c4, c3, c2, c1))  # 깊은 것부터 키워 더한다
        self.smooth = nn.Sequential(conv(128, 128), conv(128, 128))
        self.heat, self.size, self.offset, self.angle = (nn.Sequential(conv(128, 64), nn.Conv2d(64, n, 1)) for n in (classes, 2, 2, 2))
        nn.init.constant_(self.heat[-1].bias, -2.19)  # 처음엔 모두 "없음" (focal loss 의 관례: sigmoid = 0.1)

    def forward(self, x):
        """0~1 RGB → heat (클래스) · size (w, h 0~1) · offset (칸 안 0~1) · angle (cos 2θ, sin 2θ), 모두 1/4 크기"""
        c1 = self.e1(self.stem(x))
        c2 = self.e2(c1)
        c3 = self.e3(c2)
        maps = [self.e4(c3), c3, c2, c1]
        p = self.side[0](maps[0])
        for side, m in zip(self.side[1:], maps[1:]):
            p = F.interpolate(p, size=m.shape[-2:], mode="nearest") + side(m)
        p = self.smooth(p)
        return self.heat(p).float().sigmoid(), self.size(p).float().sigmoid(), self.offset(p).float().sigmoid(), self.angle(p).float().tanh()


def giou(center, size, truth_center, truth_size):
    """(n, 2) 가운데 · 크기 (0~1) 둘 → 1 - GIoU"""
    lo, hi, tlo, thi = center - size / 2, center + size / 2, truth_center - truth_size / 2, truth_center + truth_size / 2
    inter = (torch.minimum(hi, thi) - torch.maximum(lo, tlo)).clamp(min=0).prod(-1)
    union = size.prod(-1) + truth_size.prod(-1) - inter
    hull = (torch.maximum(hi, thi) - torch.minimum(lo, tlo)).prod(-1).clamp(min=1e-9)
    return 1 - inter / union.clamp(min=1e-9) + (hull - union) / hull


def loss(out, heat, target, cfg):
    """target: (배치, 8, h, w) = 가운데인가 · 크기 2 · 칸 안 2 · 축 2 · 무게 → 더한 손실 · 항마다. 칸 안 자리와 상자는 가운데 칸에서, 크기와 축은 가운데 둘레의 칸들에서 (무게의 합은 물체마다 1)."""
    p = out[0].clamp(1e-4, 1 - 1e-4)
    peak = heat.eq(1).float()
    focal = -(torch.log(p) * (1 - p) ** 2 * peak + torch.log(1 - p) * p ** 2 * (1 - heat) ** 4 * (1 - peak)).sum() / peak.sum().clamp(min=1)
    b, y, x = torch.nonzero(target[:, 0], as_tuple=True)
    size, offset = (o[b, :, y, x] for o in out[1:3])
    truth, weight = target[b, 1:, y, x], target[:, 7:]
    n, cell = max(len(b), 1), size.new_tensor([heat.shape[3], heat.shape[2]])
    at = torch.stack([x, y], 1)
    terms = {"heat": focal, "size": cfg.w_size * ((out[1] - target[:, 1:3]).abs() * weight).sum() / n, "offset": cfg.w_offset * (offset - truth[:, 2:4]).abs().sum() / n,
             "giou": cfg.w_giou * giou((at + offset) / cell, size, (at + truth[:, 2:4]) / cell, truth[:, 0:2]).sum() / n, "angle": cfg.w_angle * ((out[3] - target[:, 5:7]) ** 2 * weight).sum() / n}
    return sum(terms.values()), terms
