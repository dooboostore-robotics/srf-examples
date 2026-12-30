"""앱의 global costmap (지도 + 라이다가 본 것, 팽창) 과 navfn 을 세상 여럿에 한꺼번에. 답안은 world/out/plans.txt (진짜 C++ 이 낸 것), 시험이 견준다.
칸 (j, i) = (y, x), 비용은 nav2 와 같다: 254 막힘 · 253 몸이 닿는다 · 255 모른다 (지나갈 수 있다) · 그 아래는 가까울수록 크다."""
import math

import numpy as np
import torch

LETHAL, INSCRIBED, UNKNOWN = 254, 253, 255
NEAR = 0.3  # 로봇에서 이 안은 INSCRIBED 도 지난다 (벽 옆에 선 로봇)
STEPS = [(di, dj) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]


def shifted(x, di, dj, fill):
    """칸 (j, i) 에 (j + dj, i + di) 의 값을. 밖은 fill."""
    h, w = x.shape[-2:]
    return torch.nn.functional.pad(x, (1, 1, 1, 1), value=fill)[..., 1 + dj : 1 + dj + h, 1 + di : 1 + di + w]


class Planner:
    def __init__(self, path, bodies, radius, scaling, tolerance, device):
        """path: map.txt. bodies: (몸, 꼭짓점, 2), 원점을 품은 볼록 다각형. radius · scaling: inflation_layer 의 값. tolerance: GridBased.tolerance"""
        head, costs = path.read_text().split("\n", 1)
        self.width, self.height, self.resolution, *origin = (f(v) for f, v in zip((int, int, float, float, float), head.split()))
        costs = np.array(costs.split(), int).reshape(self.height, self.width)
        self.origin, self.tolerance = torch.tensor(origin, device=device), tolerance
        self.walls, self.unknown = torch.tensor(costs == LETHAL, device=device), torch.tensor(costs == UNKNOWN, device=device)
        j, i = torch.meshgrid(torch.arange(self.height, device=device), torch.arange(self.width, device=device), indexing="ij")
        self.cells = torch.stack([i, j], -1)
        self.centers = self.world(self.cells)
        # 팽창: 막힌 칸에서 같은 거리에 있는 칸들을 한 채널로
        reach = math.ceil(radius / self.resolution)
        offsets = [(math.hypot(a, b) * self.resolution, a, b) for a in range(-reach, reach + 1) for b in range(-reach, reach + 1)]
        distances = sorted({d for d, *_ in offsets if 0 < d <= radius})
        self.rings = torch.zeros(len(distances), 1, 2 * reach + 1, 2 * reach + 1, device=device)
        for d, a, b in offsets:
            if d in distances:
                self.rings[distances.index(d), 0, b + reach, a + reach] = 1.0
        edge = bodies.roll(-1, 1) - bodies
        inscribed = ((bodies[..., 0] * edge[..., 1] - bodies[..., 1] * edge[..., 0]) / edge.norm(dim=2).clamp(min=1e-9)).where(edge.norm(dim=2) > 1e-6, torch.inf).amin(1)
        self.values = torch.tensor([[INSCRIBED if d <= r else int(252.0 * math.exp(-scaling * (d - r))) for d in distances] for r in inscribed.tolist()], device=device)

    def world(self, cells):
        return (cells + 0.5) * self.resolution + self.origin

    def cell(self, points):
        """(…, 2) → 칸 (i, j) 와 지도 안인가."""
        at = ((points - self.origin) / self.resolution).floor().long()
        inside = ((at >= 0) & (at < torch.tensor([self.width, self.height], device=at.device))).all(-1)
        return at, inside

    def costs(self, marks, body):
        """marks (세상, 높이, 너비): 라이다가 본 칸. body (세상,): 어느 몸인가."""
        lethal = self.walls | marks
        near = torch.nn.functional.conv2d(lethal[:, None].float(), self.rings, padding=self.rings.shape[-1] // 2) > 0.5
        cost = (near * self.values[body][..., None, None]).amax(1)
        return torch.where(lethal, LETHAL, torch.where(self.unknown & (cost < INSCRIBED), UNKNOWN, cost))

    def at(self, costs, points):
        """점마다 (세상, 점, 2) 의 비용. 지도 밖은 0 (앱처럼 안 본다)."""
        cell, inside = self.cell(points)
        flat = (cell[..., 1] * self.width + cell[..., 0]).clamp(0, self.width * self.height - 1)
        return torch.where(inside, costs.flatten(1).gather(1, flat), 0)

    def valid(self, costs, ways, last, robot):
        """is_path_valid: 로봇에 가장 가까운 점부터 끝점 앞까지 막힌 점이 없나. ways (세상, 점, 2), last: 끝점의 번호"""
        far, k = (ways - robot[:, None]).norm(dim=2), torch.arange(ways.shape[1], device=ways.device)
        cost, live = self.at(costs, ways), k < last[:, None]
        nearest = far.where(k <= last[:, None], torch.inf).argmin(1, keepdim=True)
        return ~(live & (k >= nearest) & ((cost == LETHAL) | ((cost == INSCRIBED) & (far > NEAR)))).any(1)

    def plan(self, costs, start, goal):
        """navfn (Dijkstra). 돌려주는 것: 길 (세상, 점, 2) 은 칸 가운데들, 끝점의 번호, 길이 있나."""
        n, device = len(costs), costs.device
        (s, s_in), (g, g_in) = self.cell(start), self.cell(goal)
        s, each = s.clamp(min=0).minimum(torch.tensor([self.width - 1, self.height - 1], device=device)), torch.arange(n, device=device)
        from_start = (self.cells - s[:, None, None]).square().sum(3)
        free = (costs < INSCRIBED) | (costs == UNKNOWN)
        stuck = ~free[each, s[:, 1], s[:, 0]]
        # 막힌 목표는 tolerance 안의 가장 가까운 칸으로. 같은 거리면 x, 그다음 y 가 작은 쪽 (C++ 이 훑는 차례)
        to_goal = (self.cells - g[:, None, None]).square().sum(3).double()
        order = (self.cells[..., 0] * self.height + self.cells[..., 1]) / (self.width * self.height)
        score = (to_goal + 0.5 * order).where(free & (to_goal <= int(self.tolerance / self.resolution) ** 2), torch.inf)
        best, at = score.flatten(1).min(1)
        found = s_in & g_in & (costs[each, s[:, 1], s[:, 0]] != LETHAL) & best.isfinite()
        ok = free | (stuck[:, None, None] & (costs != LETHAL) & (from_start <= int((NEAR / self.resolution) ** 2)))
        # 칸마다 시작에서 오는 가장 싼 값: 안 바뀔 때까지 이웃에서 받는다
        step = 50.0 + 0.8 * costs.where(costs != UNKNOWN, INSCRIBED - 1).double()
        total = torch.full(costs.shape, torch.inf, dtype=torch.double, device=device)
        total[each, s[:, 1], s[:, 0]] = 0.0
        opens = {(di, dj): ok & shifted(ok, di, 0, False) & shifted(ok, 0, dj, False) if di and dj else ok for di, dj in STEPS}  # 모서리를 가로지르지 않는다
        offers = lambda: torch.stack([(shifted(total, di, dj, torch.inf) + math.hypot(di, dj) * step).where(opens[di, dj], torch.inf) for di, dj in STEPS])
        while True:
            before = total
            for _ in range(16):
                total = torch.minimum(total, offers().amin(0))
            if torch.equal(before, total):
                break
        found &= total.flatten(1).gather(1, at[:, None])[:, 0].isfinite()
        # 값이 똑같은 길이 여럿이면 C++ 이 먼저 꺼내는 이웃: 시작에서 싼 쪽, 그다음 x, y 가 작은 쪽 (STEPS 의 차례)
        offer = offers()
        source = torch.stack([shifted(total, di, dj, torch.inf) for di, dj in STEPS]).where(offer == offer.amin(0), torch.inf)
        came = ((source == source.amin(0)) * torch.arange(len(STEPS), 0, -1, device=device)[:, None, None, None]).argmax(0).flatten(1)
        moves = torch.tensor([dj * self.width + di for di, dj in STEPS], device=device)
        home, now, back = s[:, 1] * self.width + s[:, 0], at, [at]
        while (going := found & (now != home)).any():
            now = torch.where(going, now + moves[came.gather(1, now[:, None])[:, 0]], now)
            back.append(now)
        back = torch.stack(back, 1)  # 목표 → 시작, 다 온 뒤에는 시작이 되풀이된다
        last = (back != home[:, None]).sum(1) * found
        k = (last[:, None] - torch.arange(back.shape[1], device=device)).clamp(min=0)
        flat = back.gather(1, k)
        return self.world(torch.stack([flat % self.width, flat // self.width], 2)), last, found


def resample(ways, last, spacing):
    """꺾은선을 따라 spacing 마다의 점과 끝점 (command.py 가 파일의 길에 하는 것과 같다). (세상, 점, 2), 끝점의 번호"""
    k = torch.arange(ways.shape[1], device=ways.device)
    ways = ways.gather(1, torch.minimum(k, last[:, None])[..., None].expand(-1, -1, 2))
    length = (ways[:, 1:] - ways[:, :-1]).norm(dim=2)
    along = torch.cat([torch.zeros_like(length[:, :1]), length.cumsum(1)], 1)
    count = ((along[:, -1] - spacing / 2) / spacing).ceil().long().clamp(min=1)
    marks = torch.arange(int(count.max()) + 1, device=ways.device) * spacing
    marks = torch.where(torch.arange(len(marks), device=ways.device) < count[:, None], marks, along[:, -1:])
    i = (torch.searchsorted(along, marks.contiguous(), right=True) - 1).clamp(max=length.shape[1] - 1)
    t = ((marks - along.gather(1, i)) / length.gather(1, i).clamp(min=1e-9)).clamp(0, 1)[..., None]
    a, b = (ways.gather(1, (i + d)[..., None].expand(-1, -1, 2)) for d in (0, 1))
    return a + t * (b - a), count
