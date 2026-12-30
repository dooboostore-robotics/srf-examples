"""빈 벨트와 견줘 물건의 상자를 찾는다: 카메라가 서 있고 벨트가 비어 보이는 사진 묶음 (RECLAIM) 에만 맞다. 정답이 아니라 밑그림이다: 사람이 보고 고른 것만 쓴다"""
import cv2
import numpy as np


class BeltBoxes:
    def __init__(self, pictures, sides=(0.01, 0.99), least=0.0012):
        """pictures: 같은 카메라의 사진 여러 장 (BGR). sides: 벨트의 왼쪽 · 오른쪽 끝 · least: 사진 넓이의 이만큼은 되어야 물건"""
        stack = np.stack([self.soft(p) for p in pictures])
        self.empty = np.median(stack, axis=0)
        self.noise = np.median(np.abs(stack - self.empty), axis=0).max(2) + 1.5
        self.sides, self.least = sides, least

    def soft(self, picture):
        return cv2.GaussianBlur(picture, (0, 0), 2.5).astype(np.float32)

    def find(self, picture):
        """→ [(x0, y0, x1, y1, 채워진 몫)] 화소"""
        far = np.abs(self.soft(picture) - self.empty).max(2) / self.noise
        far[:, :int(self.sides[0] * far.shape[1])] = far[:, int(self.sides[1] * far.shape[1]):] = 0
        sure, maybe = far > 9, far > 4.5
        count, parts = cv2.connectedComponents(maybe.astype(np.uint8))
        keep = np.zeros(count, bool)
        keep[np.unique(parts[sure])] = True
        keep[0] = False
        mask = cv2.morphologyEx(keep[parts].astype(np.uint8), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (17, 17)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
        _, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        return [(x, y, x + w, y + h, area / (w * h)) for x, y, w, h, area in stats[1:].tolist() if area > self.least * mask.size]
