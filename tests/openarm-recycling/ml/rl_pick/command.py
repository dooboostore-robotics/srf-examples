"""RlPickCommand — 판마다 집을 자리: 닿는 데 전체에서 고르게. 물건은 벨트를 타고 와서 그때 그 자리를 지난다."""
import torch
from srf_gym.commands.base_command import BaseCommand


class RlPickCommand(BaseCommand):
    def __init__(self, cfg):
        self.cfg = cfg

    def sample(self, k, generator):
        """dict: at (k, 2) 집을 x · y, when (k,) 거기 오는 때, speed (k,) 벨트의 빠르기 (+y 쪽이 +), yaw (k,)"""
        cfg, device = self.cfg, generator.device
        uniform = lambda low, high: low + (high - low) * torch.rand(k, generator=generator, device=device)
        other = uniform(*cfg.other_speeds) * (uniform(0, 1) > 0.25)
        speed = torch.where(uniform(0, 1) < cfg.others, other, cfg.speed)
        back = uniform(0, 1) < (0.5 if cfg.both_ways else 1.0)
        return {
            "at": torch.stack([uniform(*cfg.across), uniform(*cfg.along)], 1),
            "when": uniform(*cfg.when),
            "speed": torch.where(back, -speed, speed),
            "yaw": uniform(-torch.pi, torch.pi),
        }
