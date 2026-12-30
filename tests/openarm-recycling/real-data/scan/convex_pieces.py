"""그물을 볼록 조각 몇 개로: 한 축을 따라 자르고 조각마다 볼록 껍질. 병 · 캔 · 상자처럼 축을 따라 굵기가 바뀌는 것에 맞다
  자르는 자리는 조각들의 부피를 합친 것이 가장 작게 (동적 계획). 속이 빈 것은 채워지고, 손잡이의 구멍은 막힌다: excess 가 알려 준다"""
import numpy as np
from scipy.spatial import ConvexHull

from scan.mesh import Mesh

SLABS = 40
PIECE_COST = 0.004  # 조각 하나를 더 쓰려면 온 껍질 부피의 이만큼은 줄어야 한다


class ConvexPieces:
    def __init__(self, mesh: Mesh, most: int = 8, corners: int = 60):
        self.corners = corners
        whole = ConvexHull(mesh.points).volume
        cuts = [self.cut(mesh, axis, most, whole * PIECE_COST) for axis in range(3)]
        _, points = min(cuts, key=lambda one: one[0])
        self.pieces = [self.simple(p) for p in points]
        self.volume = sum(ConvexHull(p).volume for p in self.pieces)

    def cut(self, mesh, axis, most, cost):
        """→ (값, 조각마다의 점)"""
        low, high = mesh.points[:, axis].min(), mesh.points[:, axis].max()
        planes = np.linspace(low, high, SLABS + 1)
        slabs = self.slabs(mesh, axis, planes)
        hull, best = {}, np.full((most + 1, SLABS + 1), np.inf)
        best[0, 0], back = 0, {}
        for i in range(SLABS):
            points = slabs[i]
            for j in range(i + 1, SLABS + 1):
                if j > i + 1:
                    points = np.concatenate([points, slabs[j - 1]])
                shape = ConvexHull(points, qhull_options="QJ")
                points = points[shape.vertices]
                hull[i, j] = points, shape.volume
        for n in range(1, most + 1):
            for j in range(1, SLABS + 1):
                for i in range(j):
                    value = best[n - 1, i] + hull[i, j][1] + cost
                    if value < best[n, j]:
                        best[n, j], back[n, j] = value, i
        n, j, points = int(best[:, SLABS].argmin()), SLABS, []
        value = best[n, SLABS]
        while n:
            i = back[n, j]
            points.append(hull[i, j][0])
            n, j = n - 1, i
        return value, points[::-1]

    def slabs(self, mesh, axis, planes):
        """켜마다의 점: 그 안의 꼭짓점과 모서리가 자르는 면을 지나는 자리"""
        points, edges = mesh.points, np.unique(np.sort(np.concatenate([mesh.faces[:, [0, 1]], mesh.faces[:, [1, 2]], mesh.faces[:, [2, 0]]]), 1), axis=0)
        a, b = points[edges[:, 0]], points[edges[:, 1]]
        crossing = []
        for plane in planes:
            hit = (a[:, axis] - plane) * (b[:, axis] - plane) < 0
            t = (plane - a[hit, axis]) / (b[hit, axis] - a[hit, axis])
            crossing.append(a[hit] + t[:, None] * (b[hit] - a[hit]))
        inside = [(points[:, axis] >= planes[i]) & (points[:, axis] <= planes[i + 1]) for i in range(SLABS)]
        return [np.concatenate([points[inside[i]], crossing[i], crossing[i + 1]]) for i in range(SLABS)]

    def simple(self, points):
        """꼭짓점을 corners 개로: 지금 껍질에서 가장 멀리 나간 점부터 더한다"""
        ends = [f(points[:, k]) for k in range(3) for f in (np.argmin, np.argmax)]
        chosen = sorted(set(ends + [int(np.argmax(points @ d)) for d in np.random.default_rng(0).normal(size=(4, 3))]))
        while len(chosen) < min(self.corners, len(points)):
            hull = ConvexHull(points[chosen], qhull_options="QJ")
            out = (points @ hull.equations[:, :3].T + hull.equations[:, 3]).max(1)
            far = int(out.argmax())
            if out[far] < 1e-4 or far in chosen:
                break
            chosen.append(far)
        chosen = points[chosen]
        return chosen[ConvexHull(chosen, qhull_options="QJ").vertices]

    def outside(self, points) -> np.ndarray:
        """점마다 조각들 밖으로 나간 거리 (m, 안이면 0)"""
        out = [(points @ h.equations[:, :3].T + h.equations[:, 3]).max(1) for h in map(ConvexHull, self.pieces)]
        return np.maximum(np.min(out, axis=0), 0)
