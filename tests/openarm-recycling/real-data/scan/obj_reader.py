"""OBJ 한 장 (Google Scanned Objects · YCB)"""
from pathlib import Path

import numpy as np

from scan.mesh import Mesh


class ObjReader:
    def read(self, folder: Path, part: str | None = None) -> Mesh:
        points, uvs, corners = [], [], []
        with next(folder.rglob("*.obj")).open(encoding="utf-8", errors="replace") as lines:
            for line in lines:
                word = line.split()
                if not word:
                    continue
                if word[0] == "v":
                    points.append([float(x) for x in word[1:4]])
                elif word[0] == "vt":
                    uvs.append([float(x) for x in word[1:3]])
                elif word[0] == "f":
                    face = [tuple(int(x) for x in corner.split("/")[:2]) for corner in word[1:]]
                    corners += [(face[0], face[i], face[i + 1]) for i in range(1, len(face) - 1)]
        pairs, faces = np.unique(np.array(corners).reshape(-1, 2), axis=0, return_inverse=True)  # OBJ 는 자리와 무늬를 따로 센다
        picture = next(p for p in sorted(folder.rglob("*.png")) if "thumbnail" not in str(p))
        return Mesh(np.array(points)[pairs[:, 0] - 1], np.array(uvs)[pairs[:, 1] - 1], faces.reshape(-1, 3), picture)
