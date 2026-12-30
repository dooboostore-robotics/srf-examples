"""WristEye — 손목의 뎁스 카메라 (D405) 를 줄인 영상, 진짜처럼 빈 곳과 흔들림이 있게."""
import torch
from srf_gym.sensors import RayCaster


class WristEye(RayCaster):
    def __init__(self, world, body, cfg, groups):
        """body: 카메라의 링크 (x 앞 · y 왼쪽 · z 위)"""
        self.cfg, self.device = cfg, world.device
        focal = cfg.focal * cfg.width
        v, u = torch.meshgrid(torch.arange(cfg.height) - (cfg.height - 1) / 2, torch.arange(cfg.width) - (cfg.width - 1) / 2, indexing="ij")
        out = torch.stack([torch.ones_like(u), -u / focal, -v / focal], -1).reshape(-1, 3)
        length = out.norm(dim=1, keepdim=True)
        super().__init__(world, world.model.body(body).id, out / length, groups)
        self.out, self.straight = out.to(world.device), (1 / length[:, 0]).to(world.device)
        n = world.num_envs
        self.origin, self.holes = torch.zeros(n, 3, device=world.device), torch.zeros(n, device=world.device)
        self.other_side = torch.zeros(n, dtype=torch.bool, device=world.device)

    @property
    def size(self):
        return 1, self.cfg.height, self.cfg.width

    def reset(self, mask, random):
        """새 판: 카메라가 비켜 있는 쪽 · 붙인 자리의 어긋남 · 물건이 얼마나 안 보이나"""
        cfg, n = self.cfg, len(self.origin)
        rand = lambda *shape: torch.rand(n, *shape, generator=random, device=self.device)
        other, origin = rand() < 0.5, (2 * rand(3) - 1) * cfg.shift
        origin[:, 1] += other * cfg.side
        holes = torch.where(rand() < cfg.clear, cfg.clear_holes[0] + (cfg.clear_holes[1] - cfg.clear_holes[0]) * rand(), 0.0)
        for value, new in ((self.other_side, other), (self.origin, origin), (self.holes, holes)):
            value[mask] = new[mask]

    def look(self, frame, at, item, axes, half, random):
        """(세상, 1, 세로, 가로): 앞으로 잰 거리 / far, 못 잰 곳은 0. frame · at: 카메라, item · axes · half: 물건 — 모두 월드에서"""
        cfg, shape = self.cfg, (-1, self.cfg.height, self.cfg.width)
        depth = (self.read() * self.straight).clamp(max=cfg.far)
        rand = lambda: torch.rand(depth.shape, generator=random, device=self.device)
        points = (depth[:, :, None] * self.out + self.origin[:, None]) @ frame.transpose(1, 2) + at[:, None]
        on_item = (((points - item[:, None]) @ axes).abs() < half[:, None] + 0.004).all(2)
        image = depth.view(shape)
        cliff = torch.zeros_like(image, dtype=torch.bool)
        across, down = (image[:, :, 1:] - image[:, :, :-1]).abs() > cfg.step, (image[:, 1:] - image[:, :-1]).abs() > cfg.step
        cliff[:, :, 1:] |= across
        cliff[:, :, :-1] |= across
        cliff[:, 1:] |= down
        cliff[:, :-1] |= down
        gone = (depth < cfg.near) | (rand() < cfg.holes) | (on_item & (rand() < self.holes[:, None])) | (cliff.view(depth.shape) & (rand() < cfg.edge))
        depth = depth * (1 + cfg.noise * torch.randn(depth.shape, generator=random, device=self.device))
        return (torch.where(gone, 0.0, depth) / cfg.far).view(-1, *self.size)
