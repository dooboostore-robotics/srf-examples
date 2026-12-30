import math
from pathlib import Path

import torch
import torch.nn.functional as F
from crops import Crops
from make_crops import WIDE
from sorter_net import SorterNet
from srf_gym.detect.look import Look
from srf_gym.supervised import SupervisedTrainer


class SorterTrainer(SupervisedTrainer):
    """cfg.data 의 train · val (make_crops.py) 로 SorterNet 을 처음부터"""

    def __init__(self, cfg, run):
        super().__init__(cfg, run)
        self.train, self.val, self.look = Crops(Path(cfg.data) / "train"), Crops(Path(cfg.data) / "val"), Look(cfg)
        self.count = cfg.limit or len(self.train)
        self.steps = self.count // cfg.batch

    def make_net(self):
        return SorterNet(len(self.cfg.classes), self.cfg.channels)

    def batches(self, epoch):
        pick = torch.utils.data.WeightedRandomSampler(self.train.weights(), self.count)
        return torch.utils.data.DataLoader(self.train, self.cfg.batch, sampler=pick, drop_last=True, num_workers=self.cfg.workers, pin_memory=self.cfg.device == "cuda")

    def view(self, x, scale, turn, shift, flip):
        """넉넉히 오린 것에서 scale 배의 창을 turn 만큼 돌려 side 로"""
        c, s = scale / WIDE * turn.cos(), scale / WIDE * turn.sin()
        spot = torch.stack([torch.stack([c * flip, -s, shift[:, 0]], 1), torch.stack([s * flip, c, shift[:, 1]], 1)], 1)
        return F.grid_sample(x, F.affine_grid(spot, (len(x), 3, self.cfg.side, self.cfg.side), align_corners=False), padding_mode="border", align_corners=False)

    def loss(self, net, batch):
        cfg = self.cfg
        x, cls = (part.to(cfg.device, non_blocking=True) for part in batch)
        draw = lambda lo, hi: lo + (hi - lo) * torch.rand(len(x), device=x.device)
        x = self.view(x.float() / 255, draw(*cfg.scale), draw(0, 2 * math.pi), torch.stack([draw(-cfg.shift, cfg.shift), draw(-cfg.shift, cfg.shift)], 1) * 2 / WIDE, draw(-1, 1).sign())
        with self.autocast():
            out = net(self.look(x))
        return F.cross_entropy(out, cls, label_smoothing=0.05), {}

    @torch.no_grad()
    def evaluate(self, net, epoch):
        classes = len(self.cfg.classes)
        right, count = torch.zeros(classes), torch.zeros(classes)
        for x, cls in torch.utils.data.DataLoader(self.val, self.cfg.batch):
            still = torch.zeros(len(x), device=self.cfg.device)
            x = self.view(x.to(self.cfg.device).float() / 255, still + self.cfg.wide, still, torch.stack([still, still], 1), still + 1)
            hit = net(x).argmax(1).cpu() == cls
            right += torch.bincount(cls[hit], minlength=classes)
            count += torch.bincount(cls, minlength=classes)
        each = right / count.clamp(min=1)
        score = each[count > 0].mean().item()
        return score, {f"val/{name}": v.item() for name, v in zip(self.cfg.classes, each)}, f"val {score:.3f}"
