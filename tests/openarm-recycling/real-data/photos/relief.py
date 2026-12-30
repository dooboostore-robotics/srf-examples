"""오린 사진 하나 → 그 윤곽대로 부푼 납작한 물건의 그물 (위 · 아래에 같은 사진). 눌린 것 · 봉지 · 종이는 위에서 본 것이 곧 겉모양이다"""
import cv2
import numpy as np
from scipy.spatial import Delaunay

from photos.cutout import Cutout


class Relief:
    def __init__(self, cutout: Cutout, long: float, thick: float, relief: float, edge=1.0, cells=70):
        """long: 긴 변 (m) · thick: 가장 두꺼운 곳 (m) · relief: 사진의 밝고 어두움이 주름으로 솟는 높이 (m) · edge: 가장자리에서 두꺼워지는 데까지 (가운데까지의 몫). 1 = 봉지처럼 둥글게, 작으면 각이 선다"""
        mask = cutout.mask
        points = cv2.findNonZero(mask)
        (_, _), (w, h), angle = cv2.minAreaRect(points)
        if w < h:
            angle += 90
        self.scale = long / max(w, h)
        self.area = float(np.count_nonzero(mask)) * self.scale ** 2  # m², 위에서 본 것
        inside = cv2.erode(mask, np.ones((3, 3), np.uint8), iterations=3)  # 테두리에 묻은 바탕색을 버린다
        ring = max(cv2.findContours(inside, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)[:, 0].astype(np.float32)
        step = max(w, h) / cells
        ring = ring[np.unique(np.linspace(0, len(ring) - 1, max(24, round(cv2.arcLength(ring[:, None], True) / step))).round().astype(int))]
        deep = cv2.distanceTransform(cv2.drawContours(np.zeros_like(mask), [ring.round().astype(np.int32)], -1, 1, -1), cv2.DIST_L2, 5)
        gx, gy = np.meshgrid(np.arange(0, mask.shape[1], step), np.arange(0, mask.shape[0], step))
        grid = np.stack([gx, gy], -1).reshape(-1, 2)
        grid = grid[self.at(deep, grid) > 0.6 * step]
        flat = np.concatenate([ring, grid])
        faces = Delaunay(flat).simplices
        middle = flat[faces].mean(1)
        faces = faces[[cv2.pointPolygonTest(ring[:, None], (float(x), float(y)), False) > 0 for x, y in middle]]
        a, b, c = (flat[faces[:, i]] for i in range(3))
        turned = np.cross(b - a, c - a) > 0  # 사진은 y 가 아래로: 위에서 보아 반시계가 되게
        faces[turned] = faces[turned][:, ::-1]

        round_ = 1 - np.clip(self.at(deep, flat) / (edge * deep.max()), 0, 1)
        high = thick / 2 * np.sqrt(np.clip(1 - round_ ** 2, 0, 1))
        light = cv2.cvtColor(cutout.picture, cv2.COLOR_BGR2GRAY).astype(np.float32)
        light = cv2.GaussianBlur(light, (0, 0), step * 0.6) - cv2.GaussianBlur(light, (0, 0), step * 5)
        bumps = relief * np.clip(self.at(light, flat) / (2 * light[mask > 0].std() + 1e-6), -1, 1) * np.clip(high / (thick / 4), 0, 1)
        n, rim = len(flat), len(ring)
        c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
        spot = (flat - points.reshape(-1, 2).mean(0)) * self.scale @ np.array([[c, -s], [s, c]]) * [1, -1]
        top, low = np.column_stack([spot, 1.4 * high + bumps]), np.column_stack([spot, -1.5 * high + bumps])
        low[:, 2] *= 0.4  # 벨트에 닿은 쪽은 납작하다
        top[:rim, 2] = low[:rim, 2] = 0.0
        self.points = np.concatenate([top, low[rim:]])
        under = np.where(faces < rim, faces, faces - rim + n)[:, ::-1]  # 테두리는 위아래가 같이 쓴다
        self.faces = np.concatenate([faces, under])
        clear = self.at(cutout.plain(), flat)[faces].mean(1) > 0.5
        self.clear = np.concatenate([clear, clear])  # 면마다: 투명한 자리인가
        steep = np.clip(1 - self.at(deep, flat) / (0.3 * deep.max()), 0, 1)[:, None]  # 옆면은 가장자리 안쪽의 색을 늘려 쓴다
        slope = np.stack([self.at(g, flat) for g in np.gradient(cv2.GaussianBlur(deep, (0, 0), step))[::-1]], -1)
        slope /= np.maximum(np.linalg.norm(slope, axis=1, keepdims=True), 1e-6)
        uv = (flat + slope * steep * 0.12 * deep.max()) / mask.shape[::-1] * [1, -1] + [0, 1]
        self.uv = np.concatenate([uv, uv[rim:]])
        self.points -= (self.points.max(0) + self.points.min(0)) / 2
        self.picture = self.spread(cutout.picture, cv2.erode(inside, np.ones((3, 3), np.uint8), iterations=2))

    @staticmethod
    def at(image, spots):
        x, y = np.clip(spots.round().astype(int), 0, np.array(image.shape[1::-1]) - 1).T
        return image[y, x].astype(np.float32)

    @staticmethod
    def spread(picture, inside):
        """물건의 색을 윤곽 밖으로 번지게: 테두리에서 바탕이 비치지 않는다"""
        _, near = cv2.distanceTransformWithLabels(1 - inside, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
        color = np.zeros((near.max() + 1, 3), np.uint8)
        color[near[inside > 0]] = picture[inside > 0]
        return color[near]
