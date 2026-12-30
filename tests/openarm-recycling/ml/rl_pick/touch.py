"""ContactForce — 두 모양 묶음이 서로 누르는 힘 (세상마다, N). 닿았나만 보는 srf_gym 의 ContactSensor 와 달리 얼마나 세게인지 잰다."""
import torch


class ContactForce:
    def __init__(self, world, first, second):
        """first · second: geom 마다 참 · 거짓. GPU 세상 (WarpWorld) 만: CPU 세상은 내보낼 때의 견본에만 쓰고, 거기서는 늘 0 이다."""
        self.world, self.first, self.second = world, first, second

    def read(self):
        world = self.world
        if not hasattr(world, "wp"):
            return torch.zeros(world.num_envs, device=world.device)
        contact = world.d.contact
        tensor = world.wp.to_torch
        geom, row = tensor(contact.geom).long(), tensor(contact.efc_address)[:, 0].long()
        live = (torch.arange(len(geom), device=world.device) < tensor(world.d.nacon)) & (geom >= 0).all(1) & (row >= 0)
        a, b = geom.clamp(min=0).unbind(1)
        hit = live & ((self.first[a] & self.second[b]) | (self.first[b] & self.second[a]))
        where = tensor(contact.worldid).long().clamp(0, world.num_envs - 1)
        force = tensor(world.d.efc.force)[where, row.clamp(min=0)]  # 타원 원뿔의 첫 줄이 누르는 힘이다
        return torch.zeros(world.num_envs, device=world.device).index_add_(0, where, torch.where(hit, force, 0.0))
