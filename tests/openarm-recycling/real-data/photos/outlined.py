"""윤곽 정답이 있는 사진에서 홀로 놓인 물건: Relief 가 받는 꼴 (picture · mask · plain)"""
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

    @staticmethod
    def whole(things, k, size):
        """k 번째 물건이 다 보이나: 사진 끝에 안 잘리고, 다른 윤곽과 안 닿고, 파인 데가 적다 (파인 것은 대개 위에 얹힌 것의 자국)"""
        _, (x0, y0, x1, y1), rings = things[k]
        if len(rings) != 1 or x0 < 8 or y0 < 8 or x1 > size[0] - 8 or y1 > size[1] - 8 or min(x1 - x0, y1 - y0) < 40:
            return False
        if cv2.contourArea(rings[0]) < 0.8 * cv2.contourArea(cv2.convexHull(rings[0])):
            return False
        mine = np.zeros((int(y1 - y0) + 24, int(x1 - x0) + 24), np.uint8)
        other, move = mine.copy(), np.array([x0 - 12, y0 - 12])
        cv2.fillPoly(mine, [np.round(rings[0] - move).astype(np.int32)], 1)
        for j, thing in enumerate(things):
            if j != k:
                for ring in thing[2]:
                    cv2.fillPoly(other, [np.round(ring - move).astype(np.int32)], 1)
        return not (cv2.dilate(mine, np.ones((13, 13), np.uint8)) & other).any()

    def plain(self):
        return np.zeros(self.mask.shape, bool)  # 투명한 자리는 정답에 없다
