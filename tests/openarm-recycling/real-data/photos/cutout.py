"""바탕이 고른 사진에서 물건 하나를 오린다: 가장자리에서 바탕의 빛을 어림해 (그늘진 벽도 바탕이다) 그것과 다른 곳을 찾는다. 그림자는 결이 없고 색이 옅어서 갈린다"""
import cv2
import numpy as np


class Cutout:
    def __init__(self, picture, colored=20.0, darker=75.0, detail=3.0):
        """바탕과 다른 색 (Lab 의 a, b) · 어두움 · 결 (밝기의 라플라시안) 이 이보다 크면 물건이다. 투명한 병 · 비닐은 결로만 보인다"""
        self.picture = picture
        lab = cv2.cvtColor(picture, cv2.COLOR_BGR2LAB).astype(np.float32)
        self.away = lab - self.back(lab)
        fine = np.abs(cv2.Laplacian(cv2.GaussianBlur(lab[..., 0], (0, 0), 1.2), cv2.CV_32F))
        sure = (np.hypot(self.away[..., 1], self.away[..., 2]) > colored) | (self.away[..., 0] < -darker) | (cv2.GaussianBlur(fine, (0, 0), 1.5) > detail)
        reach = max(9, round(0.045 * max(sure.shape))) | 1  # 매끈한 몸은 윤곽의 결을 이어서 메운다
        closed = cv2.morphologyEx(sure.astype(np.uint8), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (reach, reach)))
        square = np.zeros_like(closed)  # 네모에 가까운 것 (전단) 은 네모로 채운다: 바탕과 같은 흰 자리가 뚫리지 않게
        rings, _ = cv2.findContours(self.largest(closed), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if rings and cv2.contourArea(rings[0]) > 0.88 * np.prod(cv2.minAreaRect(rings[0])[1]):
            cv2.fillPoly(square, [cv2.convexHull(rings[0])], 1)
        self.mask = cv2.erode(np.maximum(self.largest(closed), square), np.ones((3, 3), np.uint8))  # 흐리게 한 만큼 부푼 테두리

    @staticmethod
    def back(lab):
        h, w = lab.shape[:2]
        y, x = np.mgrid[0:h, 0:w].astype(np.float32) / max(h, w)
        terms = np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], -1)
        edge = np.zeros((h, w), bool)
        rim = round(0.05 * min(h, w))
        edge[:rim], edge[-rim:], edge[:, :rim], edge[:, -rim:] = True, True, True, True
        for _ in range(3):  # 물건이 가장자리에 걸친 곳은 빼며 다시
            back = terms @ np.linalg.lstsq(terms[edge], lab[edge], rcond=None)[0]
            edge &= np.linalg.norm(lab - back, axis=-1) < 25
        return back

    @staticmethod
    def largest(mask):
        """가장 큰 덩어리 하나, 구멍 없이. 가는 꼬리 (그림자의 테두리) 는 자른다"""
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
        rings, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        return cv2.drawContours(np.zeros_like(mask), [max(rings, key=cv2.contourArea)], -1, 1, -1) if rings else mask

    def plain(self):
        """물건 안에서 바탕과 색이 같은 자리: 투명한 몸 (라벨 · 뚜껑이 아닌 곳)"""
        color = cv2.medianBlur(np.clip(np.hypot(self.away[..., 1], self.away[..., 2]), 0, 255).astype(np.uint8), 9)
        return (color < 12) & (cv2.blur(self.away[..., 0], (9, 9)) > -60)
