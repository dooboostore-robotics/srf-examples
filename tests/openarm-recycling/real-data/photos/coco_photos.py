"""윤곽 정답이 있는 사진 묶음 (COCO 꼴) → (이름, 사진, [(종류, 상자, 윤곽)])"""
import json
from pathlib import Path

import cv2
import numpy as np


class CocoPhotos:
    def __init__(self, labels: Path, kinds: dict, folder: Path | None = None):
        """kinds: 그 묶음의 이름 → 우리 종류. 없는 이름은 알 수 없는 것 (종류 None): 가르치지도 배경이라 하지도 않는다"""
        self.data, self.folder = json.loads(labels.read_text()), folder or labels.parent
        names = {c["id"]: kinds.get(c["name"]) for c in self.data["categories"]}
        self.things = {}
        for one in self.data["annotations"]:
            x, y, w, h = one["bbox"]
            rings = [np.array(r, np.float32).reshape(-1, 2) for r in one["segmentation"]] if isinstance(one["segmentation"], list) else []
            self.things.setdefault(one["image_id"], []).append((names[one["category_id"]], (x, y, x + w, y + h), rings))

    def __iter__(self):
        for image in self.data["images"]:
            path = self.folder / image["file_name"]
            if not path.exists():  # 푼 폴더가 한 겹 더 깊을 때
                path = next(iter(self.folder.parent.rglob(Path(image["file_name"]).name)), None)
            picture = None if path is None else cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
            if picture is None:
                continue
            things = self.things.get(image["id"], [])
            if picture.shape[:2] != (image["height"], image["width"]):
                picture = cv2.imread(str(path))  # 정답이 돌려 놓은 사진에 적힌 묶음
                assert picture.shape[:2] == (image["height"], image["width"]), (path, picture.shape, image)
            yield image["file_name"], picture, things


def axis_of(rings, longer=1.35):
    """긴 축 (도, 화면 x 에서 아래로 +). 둥글면 None"""
    points = np.concatenate(rings) if rings else np.zeros((0, 2), np.float32)
    if len(points) < 3:
        return None
    (_, _), (w, h), angle = cv2.minAreaRect(points)
    if max(w, h) < longer * min(w, h):
        return None
    return round((angle + (0 if w >= h else 90) + 90) % 180 - 90, 1)
