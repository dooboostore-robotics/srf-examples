"""사진에서 벨트 카메라의 비율 (16:9) 로 한 자리를 오린다. 사진 밖은 사진의 평균색"""
import cv2
import numpy as np

from photos.photo_set import WIDTH


class Window:
    def __init__(self, x, y, width):
        self.x, self.y, self.width, self.height = x, y, width, width * 9 / 16

    @classmethod
    def whole(cls, picture):
        """사진을 다 담는 가장 작은 창"""
        h, w = picture.shape[:2]
        width = max(w, h * 16 / 9)
        return cls((w - width) / 2, (h - width * 9 / 16) / 2, width)

    def cut(self, picture):
        scale = WIDTH / self.width
        if scale < 0.5:  # 크게 줄일 때 계단이 지지 않게
            picture = cv2.resize(picture, None, fx=2 * scale, fy=2 * scale, interpolation=cv2.INTER_AREA)
            move, scale = 2 * scale, 0.5
        else:
            move = 1.0
        spot = np.array([[scale, 0, -self.x * move * scale], [0, scale, -self.y * move * scale]])
        return cv2.warpAffine(picture, spot, (WIDTH, WIDTH * 9 // 16), flags=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=picture.reshape(-1, picture.shape[-1]).mean(0).tolist())

    def box(self, box):
        """→ (오린 그림에서의 상자, 창 안에 남은 몫)"""
        x0, y0, x1, y1 = box
        scale, inside = WIDTH / self.width, (max(x0, self.x), max(y0, self.y), min(x1, self.x + self.width), min(y1, self.y + self.height))
        left = max(0.0, inside[2] - inside[0]) * max(0.0, inside[3] - inside[1]) / max(1e-9, (x1 - x0) * (y1 - y0))
        return [(inside[0] - self.x) * scale, (inside[1] - self.y) * scale, (inside[2] - self.x) * scale, (inside[3] - self.y) * scale], left
