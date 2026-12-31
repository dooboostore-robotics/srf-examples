"""정답 (data-make 의 labels.jsonl) 읽기."""
import json
import math
from pathlib import Path

import numpy as np

MIN_RATIO = 0.3  # 이보다 덜 보이는 것 (가려서나 화면 끝에 잘려서) 과 몇 화소뿐인 것은 hidden: 가르치지도, 배경이라 하지도 않고, 찾아도 맞지도 틀리지도 않다


def load(folder, classes, limit=0):
    """→ 영상마다 srf_gym.detect.pictures 가 읽는 꼴 + 채점이 나눠 볼 값 (camera · raised · scene · visible · truncated · crushed · lying · distance · hidden)"""
    rows = []
    with (Path(folder) / "labels.jsonl").open(encoding="utf-8") as lines:
        for line in lines:
            label = json.loads(line)
            things, hidden = [], []
            for o in label["objects"]:
                (things if o["visible"] and o["visible_ratio"] >= MIN_RATIO else hidden).append(o)
            rows.append({"image": str(Path(folder) / label["image"]), "size": (label["width"], label["height"]), "camera": label["camera"]["name"], "raised": label["scene"]["raised"], "scene": label["scene"]["seed"],
                         "cls": np.array([classes.index(o["variant"]) for o in things], int), "box": np.array([o["bbox"] for o in things], np.float32).reshape(-1, 4),
                         "angle": np.array([math.nan if o["axis_deg"] is None else math.radians(o["axis_deg"]) for o in things], np.float32),
                         "visible": np.array([o["visible_ratio"] for o in things], np.float32), "distance": np.array([o["distance"] for o in things], np.float32),
                         "truncated": np.array([o["truncated"] for o in things], bool), "crushed": np.array([o["crushed"] for o in things], bool), "lying": np.array([o["lying"] for o in things], bool),
                         "teacher": np.array([o.get("teacher", [0.0] * len(classes)) for o in things], np.float32).reshape(-1, len(classes)),
                         "hidden": np.array([o["bbox"] for o in hidden], np.float32).reshape(-1, 4)})
            if limit and len(rows) == limit:
                break
    return rows
