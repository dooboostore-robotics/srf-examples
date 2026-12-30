"""사진 한 묶음을 벨트 그림과 같은 꼴 (images/ + labels.jsonl, ../ml/object-detect/labels.py 가 읽는다) 로 쓴다"""
import json
from pathlib import Path

import cv2

WIDTH = 640  # 벨트 카메라의 그림 폭


class PhotoSet:
    def __init__(self, folder: Path):
        self.folder, self.count = folder, 0
        (folder / "images").mkdir(parents=True)
        self.lines = (folder / "labels.jsonl").open("w")

    def add(self, name: str, source: str, picture, things):
        """picture: 폭이 WIDTH 인 BGR · things: [(종류, 상자 (화소), 긴 축 (도, 없으면 None), 보이는 몫)]. 0.3 밑으로 보이는 것은 가르치지도 세지도 않는다"""
        height, width = picture.shape[:2]
        assert width == WIDTH, picture.shape
        cv2.imwrite(str(self.folder / "images" / f"{name}.jpg"), picture, [cv2.IMWRITE_JPEG_QUALITY, 95])
        objects = [{"variant": kind, "bbox": [round(float(v), 1) for v in box], "axis_deg": axis, "visible": True, "visible_ratio": round(float(seen), 3),
                    "truncated": box[0] < 2 or box[1] < 2 or box[2] > width - 2 or box[3] > height - 2, "crushed": False, "lying": True, "distance": 0.0} for kind, box, axis, seen in things if box[2] - box[0] > 2 and box[3] - box[1] > 2]
        self.lines.write(json.dumps({"image": f"images/{name}.jpg", "width": width, "height": height, "camera": {"name": source}, "scene": {"seed": self.count, "raised": 0.0}, "objects": objects}, default=bool) + "\n")
        self.lines.flush()
        self.count += 1
        return len(objects)
