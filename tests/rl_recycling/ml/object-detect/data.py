"""정답 (labels.jsonl — data-make 와 recycling-ws 의 옛 묶음이 같은 꼴) 읽기."""
import json
import math
from pathlib import Path

import numpy as np

# 순서를 바꾸지 않는다 (obb_40k 와 같다). 새 종류는 맨 뒤에.
# obstacle/gripper 는 시뮬레이터가 정답을 내지 않아 배우지 못한다 (자리만 지킨다)
CLASSES = [
    "can/coca_cola_250ml", "can/crushed_coca_cola_250ml", "pet/monster_ball_soda_220ml", "pet/monster_ball_soda_220ml_bare",
    "paper/choco_emong_190ml", "paper/matcha_emong_190ml", "obstacle/cardboard_box", "bin/can", "bin/pet", "bin/paper",
    "tag/30", "tag/31", "tag/32", "obstacle/gripper", "paper/crushed_choco_emong_190ml", "paper/crushed_matcha_emong_190ml",
    "pet/crushed_monster_ball_soda_220ml",
]
MIN_RATIO = 0.3   # 이보다 많이 가려진 것은 정답에서 뺀다
MIN_PIXELS = 6    # 회수통 · 태그 상자가 이보다 작으면 뺀다


def image_axis(label, thing):
    """누운 물품 · 박스의 긴 축이 화면에서 놓인 각 (rad, 화면 x 축에서 아래로 +). 방향이 없으면 (서 있다 · 카메라를 향한다) nan.
    세상의 자리와 yaw 를 투영한다 (윤곽에 기대지 않는다). 진짜 사진은 사람이 그은 axis_deg 를 그대로."""
    if thing.get("axis_deg") is not None:
        return math.radians(thing["axis_deg"])
    if "camera" not in label or not thing["lying"] and not thing["variant"].startswith("obstacle/"):
        return math.nan
    camera = label["camera"]
    t, r = np.array(camera["world_from_optical"]["t"]), np.array(camera["world_from_optical"]["r"]).reshape(3, 3)
    if thing.get("held"):  # 손에 쥔 것은 축이 기울어 있다
        center, along = np.array(thing["center"]), 0.04 * np.array(thing["axis"])
    else:  # 누운 물품의 축 높이 25 mm
        center, along = np.array(thing["world"]) + [0, 0, 0.025], 0.04 * np.array([math.cos(thing["yaw"]), math.sin(thing["yaw"]), 0.0])
    ends = (center + np.stack([-along, along]) - t) @ r
    if ends[:, 2].min() <= 0.02:
        return math.nan
    du, dv = np.diff(ends[:, :2] / ends[:, 2:], axis=0)[0] * [camera["fx"], camera["fy"]]
    return math.atan2(dv, du) if math.hypot(du, dv) >= 3.0 else math.nan


def labels_of(folder):
    """묶음 폴더 → 그 labels.jsonl. 라벨 파일을 바로 준 것은 그대로."""
    path = Path(folder)
    return path if path.suffix == ".jsonl" else path / "labels.jsonl"


def load(folder, only="", limit=0):
    """labels.jsonl (또는 folder 자리에 준 그 파일) → 영상마다 {"image", "size", "cls", "box" (px), "angle", "distance", "visible", "truncated", "held"} (진짜 사진은 "ignore" · "ignore_bins" 도). only: 영상 경로의 앞머리 (옛 묶음은 10_sim/ 이 test)."""
    path, rows = labels_of(folder), []
    folder = path.parent
    with path.open(encoding="utf-8") as lines:
        for line in lines:
            label = json.loads(line)
            if not label["image"].startswith(only):
                continue
            things = []
            for o in label["objects"]:
                if o["visible"] and o["bbox"] and o["visible_ratio"] >= MIN_RATIO and o["variant"] in CLASSES:
                    things.append((CLASSES.index(o["variant"]), o["bbox"], image_axis(label, o), math.nan if o["distance"] is None else o["distance"], o["visible_ratio"], o["truncated"], o.get("held", False)))
            for m in label["markers"]:  # bin_can → bin/can · tag_30 → tag/30
                name = m["name"].replace("_", "/", 1)
                if name in CLASSES and m["in_view"] and m["bbox"] and m["visible_ratio"] >= MIN_RATIO and min(np.subtract(m["bbox"][2:], m["bbox"][:2])) >= MIN_PIXELS:
                    things.append((CLASSES.index(name), m["bbox"], math.nan, math.nan, m["visible_ratio"], False, False))
            cls, box, angle, distance, visible, truncated, held = zip(*things) if things else ([],) * 7
            rows.append(dict(image=str(folder / label["image"]), size=(label["width"], label["height"]), cls=np.array(cls, int), box=np.array(box, np.float32).reshape(-1, 4), angle=np.array(angle, np.float32),
                             distance=np.array(distance, np.float32), visible=np.array(visible, np.float32), truncated=np.array(truncated, bool), held=np.array(held, bool)))
            if "ignore" in label:  # 사람이 라벨한 진짜 사진 (evaluate.fair)
                rows[-1]["ignore"] = np.array(label["ignore"], np.float32).reshape(-1, 4)
                rows[-1]["ignore_bins"] = np.array([x["bbox"] for x in label.get("ignore_bins", [])], np.float32).reshape(-1, 4)
            if limit and len(rows) == limit:
                break
    return rows
