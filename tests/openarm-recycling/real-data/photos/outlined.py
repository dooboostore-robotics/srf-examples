"""윤곽 정답이 있는 사진에서 물건 하나: Relief 가 받는 꼴 (picture · mask · plain)"""
import cv2
import numpy as np


class Outlined:
    def __init__(self, picture, box, rings, around=24):
        x0, y0, x1, y1 = (int(round(v)) for v in box)
        x0, y0 = max(0, x0 - around), max(0, y0 - around)
        self.picture = picture[y0 : y1 + around, x0 : x1 + around].copy()
        mask = np.zeros(self.picture.shape[:2], np.uint8)
        cv2.fillPoly(mask, [np.round(max(rings, key=cv2.contourArea) - [x0, y0]).astype(np.int32)], 1)  # 가장 큰 고리 하나: 안쪽 구멍은 메운다
        self.mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))

    def plain(self):
        return np.zeros(self.mask.shape, bool)  # 투명한 자리는 정답에 없다
