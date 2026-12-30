"""python3 -I test_real_data.py: 사진 없이, 지어낸 그림으로"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402
import numpy as np  # noqa: E402

from make_photo_items import outlined  # noqa: E402
from photos.kinds import ENHANCED, TACO  # noqa: E402
from photos.relief import Relief  # noqa: E402

CLASSES = {"metal", "paper", "carton", "plastic", "film", "glass", "styrofoam", "other"}


def relief_has_the_size_and_is_closed():
    picture, ring = np.full((900, 1200, 3), 200, np.uint8), cv2.ellipse2Poly((600, 450), (400, 200), 30, 0, 360, 4).astype(np.float32)
    cv2.fillPoly(picture, [ring.astype(np.int32)], (30, 60, 200))
    x, y = ring.min(0), ring.max(0)
    relief = Relief(outlined(picture, (*x, *y), [ring]), 0.12, 0.018, 0.002)
    size = np.ptp(relief.points, axis=0)
    assert 0.108 < size[0] < 0.122 and 0.05 < size[1] < 0.062 and 0.012 < size[2] < 0.024, size
    edges = np.sort(np.concatenate([relief.faces[:, [0, 1]], relief.faces[:, [1, 2]], relief.faces[:, [2, 0]]]), 1)
    assert (np.unique(edges, axis=0, return_counts=True)[1] == 2).all(), "a hole in the mesh"
    assert (np.abs(relief.picture.astype(int) - (30, 60, 200)).max() < 12), "the ground shows at the edge"


def every_name_is_one_of_our_classes():
    assert set(TACO.values()) | set(ENHANCED.values()) <= CLASSES


if __name__ == "__main__":
    relief_has_the_size_and_is_closed()
    every_name_is_one_of_our_classes()
    print("ok")
