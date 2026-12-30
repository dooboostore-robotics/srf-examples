import cv2
import numpy as np


def crop(picture, box, side, wide):
    """상자의 가운데를 가운데로, 긴 변의 wide 배인 정사각형을 side x side 로. 그림 밖은 가장자리의 색"""
    x0, y0, x1, y1 = (float(v) for v in box)
    scale = side / (max(x1 - x0, y1 - y0, 1.0) * wide)
    spot = np.array([[scale, 0, side / 2 - scale * (x0 + x1) / 2], [0, scale, side / 2 - scale * (y0 + y1) / 2]])
    return cv2.warpAffine(picture, spot, (side, side), flags=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
