"""그물 하나: 자리 (m, z 가 위) · 무늬 자리 · 삼각형 · 그림"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass
class Mesh:
    points: np.ndarray   # (n, 3)
    uv: np.ndarray       # (n, 2), v 는 위로
    faces: np.ndarray    # (m, 3)
    picture: Path

    def area(self) -> float:
        a, b, c = (self.points[self.faces[:, i]] for i in range(3))
        return float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)

    def volume(self) -> float:
        a, b, c = (self.points[self.faces[:, i]] for i in range(3))
        return float(abs(np.einsum("ij,ij->i", a, np.cross(b, c)).sum()) / 6)

    def size(self) -> np.ndarray:
        return np.ptp(self.points, axis=0)
