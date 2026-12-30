"""PreGrasp — 물건이 이미 벌린 손가락 사이에 (또는 바로 아래에) 있는 시작. 멀리서만 시작하면 손을 돌려 맞춘 자세를 우연히 만나는 일이 드물다.

팔의 자세를 미리 많이 뽑아 손끝의 높이로 늘어놓고, 물건에 맞는 높이의 것을 골라 물건을 그 손에 맞춰 놓는다: 역기구학이 필요 없다.
"""
import torch

FACING = 0.85  # |cos|: 닫는 축이 벨트의 폭에서 32 도 안
BELT = 0.44  # m: 벨트의 윗면 (로봇 좌표)


class PreGrasp:
    def __init__(self, cfg, tip_of, qpos0, arm_q, lower, upper, pose, random):
        """tip_of: ArmKinematics. 자세는 관절 한계 안에서, 기다리는 자세 (pose) 에서 너무 멀지 않게"""
        device = self.device = qpos0.device
        self.cfg, kept, count, n = cfg, [], 0, 200_000
        pose = torch.tensor(pose, device=device)
        low, high = torch.maximum(lower, pose - cfg.turn), torch.minimum(upper, pose + cfg.turn)
        while count < cfg.poses:
            joints = low + (high - low) * torch.rand(n, 7, generator=random, device=device)
            qpos = qpos0.repeat(n, 1)
            qpos[:, arm_q] = joints
            at, frame = tip_of(qpos)
            ok = (-frame[:, 2, 2] > cfg.down) & (at[:, 2] > BELT) & (at[:, 2] < BELT + 0.40) & ((at[:, 0] - 0.30).abs() < 0.165) & (at[:, 1] > 0.10) & (at[:, 1] < 0.58)
            closing = torch.atan2(frame[ok, 1, 1], frame[ok, 0, 1])
            kept.append(torch.cat([joints[ok], at[ok], closing[:, None]], 1))
            count += int(ok.sum())
        bank = torch.cat(kept)
        bank = bank[bank[:, 9].argsort()]
        aside = bank[:, 10].cos().abs() > FACING  # 닫는 축이 벨트의 폭 쪽: 기다리는 자세에서 가장 많이 돌린 손
        self.banks = [(some, some[:, 9].contiguous()) for some in (bank, bank[aside])]

    def sample(self, resting, random):
        """놓인 물건마다: 관절 (N, 7), 물건의 자리 x · y (N, 2), 물건의 yaw (N,), 할 수 있나 (N,)"""
        n = len(resting.half)
        uniform = lambda low, high: low + (high - low) * torch.rand(n, generator=random, device=self.device)
        middle, offset = resting.closing()
        tall = 2 * middle
        above = torch.where(uniform(0, 1) < 0.5, 0.0, uniform(0.0, self.cfg.above))
        want = BELT + torch.maximum(tall - 0.045, middle - 0.012).clamp(min=0.008) + above
        found = [self._draw(*bank, want, uniform(0, 1)) for bank in self.banks]
        oblong = resting.oblong()  # 긴 상자는 많이 돌린 손에서만: 가장 못 하는 것이다
        chosen, some = torch.where(oblong[:, None], found[1][0], found[0][0]), torch.where(oblong, found[1][1], found[0][1])
        yaw = chosen[:, 10] - offset
        room = 0.165 - resting.extent(yaw)[:, 0]
        return chosen[:, :7], chosen[:, 7:9], yaw, some & ((chosen[:, 7] - 0.30).abs() < room)

    @staticmethod
    def _draw(bank, height, want, where):
        """손끝이 want 높이에 있는 자세 하나, 그런 것이 있나"""
        first, last = torch.searchsorted(height, want - 0.002), torch.searchsorted(height, want + 0.004)
        return bank[(first + (where * (last - first)).long()).clamp(max=len(bank) - 1)], last > first
