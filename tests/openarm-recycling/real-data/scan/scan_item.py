"""스캔 하나 → <이름>/{piece_*.obj, visual.obj, visual.mtl, visual.jpg}. 원점은 감싸는 상자의 가운데, z 가 위, x 가 얇은 쪽"""
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy.spatial import ConvexHull

from scan.convex_pieces import ConvexPieces
from scan.mesh import Mesh

SKIN = {"paper": 0.45, "carton": 0.45, "plastic": 0.8, "metal": 1.6, "glass": 6.0, "film": 0.06, "other": 0.8}  # kg/m2, 빈 껍데기의 어림 (안쪽 벽은 세지 않는다): 판지 0.6 mm · 플라스틱 0.85 mm · 양철 0.2 mm · 유리 2.4 mm
FRICTION = {"paper": 0.45, "carton": 0.4, "plastic": 0.35, "metal": 0.3, "glass": 0.3, "film": 0.35, "other": 0.4}  # 어림


class ScanItem:
    def __init__(self, name: str, kind: str, mesh: Mesh, up: str = "z"):
        self.name, self.kind, self.mesh = name, kind, mesh
        self.place(up)
        self.pieces = ConvexPieces(mesh)

    def place(self, up):
        """세우고, 옆면을 축에 맞추고, 가운데를 원점으로"""
        points = self.mesh.points
        if up != "z":
            points = np.roll(points, 1 if up == "y" else 2, axis=1)  # 돌려도 거울상이 되지 않는다
        (_, _), (_, _), angle = cv2.minAreaRect(points[:, :2].astype(np.float32))
        c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
        points = points @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        if np.ptp(points[:, 0]) > np.ptp(points[:, 1]):
            points = points @ np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1.0]])
        self.mesh.points = points - (points.max(0) + points.min(0)) / 2

    def fit(self) -> dict:
        """조각들이 그물과 얼마나 다른가: 밖으로 나간 그물 (mm) · 채워진 부피의 몫"""
        out = self.pieces.outside(self.mesh.points) * 1000
        return {"outside_mm": round(float(np.percentile(out, 99)), 2), "volume_ratio": round(self.pieces.volume / self.mesh.volume(), 3)}

    def write(self, folder: Path) -> dict:
        folder.mkdir(parents=True)
        for i, points in enumerate(self.pieces.pieces):
            hull = ConvexHull(points)
            faces = [f if np.dot(np.cross(points[f[1]] - points[f[0]], points[f[2]] - points[f[0]]), e[:3]) > 0 else f[::-1] for f, e in zip(hull.simplices, hull.equations)]  # 앞면이 밖으로
            (folder / f"piece_{i}.obj").write_text("".join("v %.6f %.6f %.6f\n" % tuple(p) for p in points) + "".join("f %d %d %d\n" % tuple(np.array(f) + 1) for f in faces))
        m = self.mesh
        (folder / "visual.mtl").write_text("newmtl skin\nKd 1 1 1\nmap_Kd visual.jpg\n")
        (folder / "visual.obj").write_text("mtllib visual.mtl\nusemtl skin\n" + "".join("v %.6f %.6f %.6f\n" % tuple(p) for p in m.points) + "".join("vt %.6f %.6f\n" % tuple(t) for t in m.uv)
                                           + "".join("f {0}/{0} {1}/{1} {2}/{2}\n".format(*(f + 1)) for f in m.faces))
        with Image.open(m.picture) as image:
            image = image.convert("RGB")
            image.thumbnail((1024, 1024), Image.LANCZOS)
            image.save(folder / "visual.jpg", quality=92)
        return {"kind": self.kind, "size": [round(float(x), 4) for x in m.size()], "mass": round(SKIN[self.kind] * min(m.area(), ConvexHull(m.points).area), 4), "mass_from": "estimate", "friction": FRICTION[self.kind], "friction_from": "estimate",
                "pieces": len(self.pieces.pieces), "corners": max(map(len, self.pieces.pieces)), "fit": self.fit()}
