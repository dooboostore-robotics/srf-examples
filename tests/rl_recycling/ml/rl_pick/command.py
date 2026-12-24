"""RlPickCommand — 판마다 줄 집기: 물건 모양 · 서고 누움 · 미션이 본 자리."""
import torch
from srf_gym.commands.base_command import BaseCommand


class RlPickCommand(BaseCommand):
    def __init__(self, cfg, pick_x, shapes):
        self.cfg, self.pick_x, self.shapes = cfg, pick_x, shapes

    def sample(self, k, generator):
        """(모양 번호, 누웠나, 본 x, 본 y), 저마다 (k,). fixed 면 앞의 둘은 None: 환경이 정해 둔 것을 쓴다."""
        uniform = lambda low, high: low + (high - low) * torch.rand(k, generator=generator, device=generator.device)
        kind = lying = None
        if not self.cfg.fixed:
            kind = torch.randint(len(self.shapes), (k,), generator=generator, device=generator.device)
            lying = uniform(0, 1) < self.cfg.lying_ratio
        return kind, lying, self.pick_x + uniform(-1, 1) * self.cfg.spread[0], uniform(-1, 1) * self.cfg.spread[1]
