import torch.nn as nn

from srf_gym.detect.block import Block, conv


class SorterNet(nn.Module):
    """오린 그림 (0~1 RGB) → 종류마다의 점수 (softmax 앞)"""

    def __init__(self, classes, channels):
        super().__init__()
        c0, *rest = channels
        layers = [conv(3, c0, 2)]
        for before, now in zip(channels, rest):
            layers += [conv(before, now, 2), Block(now), Block(now)]
        self.body = nn.Sequential(*layers, nn.AdaptiveAvgPool2d(1), nn.Flatten(), nn.Dropout(0.2), nn.Linear(channels[-1], classes))

    def forward(self, x):
        return self.body(x).float()
