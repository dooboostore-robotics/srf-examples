"""진짜 사진에서 윤곽 정답대로 오려 낸 물건 하나 (BGR + 가장자리가 부드러운 불투명도)"""
from dataclasses import dataclass

import cv2
import numpy as np

from photos.coco_photos import axis_of


@dataclass
class Scrap:
    kind: str
    picture: np.ndarray  # (h, w, 3) 물건을 감싸는 만큼
    cover: np.ndarray    # (h, w) 0~1

    @classmethod
    def cut(cls, kind, picture, box, rings):
        """→ 쓸 수 없으면 None: 윤곽이 없거나, 작거나, 사진 끝에 잘렸다"""
        h, w = picture.shape[:2]
        x0, y0, x1, y1 = (int(round(v)) for v in box)
        if not kind or not rings or max(x1 - x0, y1 - y0) < 90 or min(x1 - x0, y1 - y0) < 25 or x0 < 3 or y0 < 3 or x1 > w - 3 or y1 > h - 3:
            return None
        scale = min(1.0, 400 / max(x1 - x0, y1 - y0))
        part = picture[y0:y1, x0:x1]
        cover = np.zeros(part.shape[:2], np.uint8)
        cv2.fillPoly(cover, [np.round(r - [x0, y0]).astype(np.int32) for r in rings], 255)
        cover = cv2.erode(cover, np.ones((3, 3), np.uint8), iterations=max(1, round(1.5 / scale)))  # 테두리에 묻은 바탕
        size = (max(2, round((x1 - x0) * scale)), max(2, round((y1 - y0) * scale)))
        return cls(kind, cv2.resize(part, size, interpolation=cv2.INTER_AREA), cv2.resize(cover, size, interpolation=cv2.INTER_AREA).astype(np.float32) / 255)

    def turned(self, angle, long):
        """돌리고 긴 변을 long 화소로 → (그림, 불투명도, 긴 축 (도))"""
        h, w = self.cover.shape
        scale = long / max(h, w)
        side = int(np.ceil(np.hypot(h, w) * scale)) + 4
        spot = cv2.getRotationMatrix2D((w / 2, h / 2), angle, scale)
        spot[:, 2] += side / 2 - np.array([w / 2, h / 2])
        flags = cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
        cover = cv2.warpAffine(self.cover, spot, (side, side), flags=flags)
        x, y, w, h = cv2.boundingRect((cover > 0.5).astype(np.uint8))
        picture = cv2.warpAffine(self.picture, spot, (side, side), flags=flags, borderMode=cv2.BORDER_REPLICATE)
        points = cv2.findNonZero((cover > 0.5).astype(np.uint8))
        part = slice(y, y + h), slice(x, x + w)
        return picture[part], cover[part], axis_of([points.reshape(-1, 2).astype(np.float32)]) if points is not None else None
