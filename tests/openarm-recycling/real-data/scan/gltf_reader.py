"""glTF 의 부품 하나 (Poly Haven). y 가 위라서 z 가 위로 돌린다"""
import json
from pathlib import Path

import numpy as np

from scan.mesh import Mesh

KIND = {5123: "<u2", 5125: "<u4", 5126: "<f4"}
WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


class GltfReader:
    def read(self, folder: Path, part: str | None = None) -> Mesh:
        self.scene = json.loads((folder / "model.gltf").read_text())
        self.data = (folder / Path(self.scene["buffers"][0]["uri"]).name).read_bytes()
        node = next(n for n in self.scene["nodes"] if n.get("name") == (part or folder.name))
        points, uvs, faces, count = [], [], [], 0
        for piece in self.scene["meshes"][node["mesh"]]["primitives"]:
            xyz = self.numbers(piece["attributes"]["POSITION"])
            points.append(np.stack([xyz[:, 0], -xyz[:, 2], xyz[:, 1]], 1))
            uvs.append(self.numbers(piece["attributes"]["TEXCOORD_0"]) * [1, -1] + [0, 1])
            faces.append(self.numbers(piece["indices"]).reshape(-1, 3).astype(int) + count)
            count += len(xyz)
        images = sorted(folder.glob("*_diff_*"))
        named = [p for p in images if p.name.startswith((part or folder.name) + "_diff")]  # shortcut: 부품에 그림이 여럿이면 하나만, 겉모양을 가르칠 때 재질마다 나눈다
        return Mesh(np.concatenate(points), np.concatenate(uvs), np.concatenate(faces), (named or images)[0])

    def numbers(self, index: int) -> np.ndarray:
        one = self.scene["accessors"][index]
        view = self.scene["bufferViews"][one["bufferView"]]
        width, kind = WIDTH[one["type"]], np.dtype(KIND[one["componentType"]])
        assert view.get("byteStride", width * kind.itemsize) == width * kind.itemsize, "interleaved buffers are not read"
        start = view.get("byteOffset", 0) + one.get("byteOffset", 0)
        return np.frombuffer(self.data, kind, one["count"] * width, start).reshape(-1, width)
