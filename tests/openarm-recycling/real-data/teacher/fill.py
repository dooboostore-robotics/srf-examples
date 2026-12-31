"""빠진 정답을 선생의 상자로 채운다: fill.py <labels 폴더> <see.py 의 파일> <trust.py 의 파일> <낼 폴더>    그림은 옮기지 않는다 (절대 경로)
정답이 많이 빠진 묶음 (photos/sources.py 의 PARTLY) 만. 사람의 정답과 조금이라도 겹치면 사람의 것이 이긴다. 문턱에 못 미치는 것은 지금처럼 가르치지도, 없다고도 하지 않는다"""
import json
import sys
from collections import Counter
from pathlib import Path

import teacher  # noqa: F401  (자리)
from cfg import BeltDetectorCfg
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from photos.sources import PARTLY  # noqa: E402

SIDE = 40  # make_train_photos.unsure 의 칸


def shared(a, b):
    """두 상자가 나눠 가진 넓이 / 작은 쪽의 넓이"""
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    return max(0, w) * max(0, h) / max(1e-9, min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1])))


def is_tile(o):
    x0, y0, x1, y1 = o["bbox"]
    return o["variant"] == "other" and o["visible_ratio"] == 0 and x1 - x0 <= SIDE and y1 - y0 <= SIDE


def fill(objects, boxes, scores, classes, least, width, height):
    """→ (채운 정답들, 더한 종류들). least: 종류마다의 문턱"""
    things, tiles, new = [o for o in objects if not is_tile(o)], [o for o in objects if is_tile(o)], []
    for box, p in zip(boxes, scores):  # 점수의 차례
        kind = classes[int(np.argmax(p))]
        if max(p) < least.get(kind, 2) or any(shared(box, o["bbox"]) > 0.3 for o in things + new) or min(box[2] - box[0], box[3] - box[1]) < 8:
            continue
        new.append({"variant": kind, "bbox": box, "axis_deg": None, "visible": True, "visible_ratio": 1.0, "truncated": box[0] < 2 or box[1] < 2 or box[2] > width - 2 or box[3] > height - 2,
                    "crushed": False, "lying": True, "distance": 0.0, "teacher": p})
    inside = lambda tile, o: o["bbox"][0] < (tile[0] + tile[2]) / 2 < o["bbox"][2] and o["bbox"][1] < (tile[1] + tile[3]) / 2 < o["bbox"][3]
    return things + new + [t for t in tiles if not any(inside(t["bbox"], o) for o in new)], [o["variant"] for o in new]


def main():
    folder, seen, trust, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]), json.loads(Path(sys.argv[3]).read_text()), Path(sys.argv[4])
    classes, added = BeltDetectorCfg().classes, Counter()
    out.mkdir(parents=True, exist_ok=True)
    with (out / "labels.jsonl").open("w") as to:
        for line, saw in zip((folder / "labels.jsonl").read_text().splitlines(), seen.read_text().splitlines(), strict=True):
            row, saw, source = json.loads(line), json.loads(saw), None
            assert row["image"] == saw["image"]
            source, row["image"] = row["camera"]["name"], str(folder / row["image"])
            if source in PARTLY:
                row["objects"], kinds = fill(row["objects"], saw["box"], saw["p"], classes, trust.get(source, {}), row["width"], row["height"])
                added.update(f"{source} {kind}" for kind in kinds)
            to.write(json.dumps(row) + "\n")
    print("added", sum(added.values()), dict(sorted(added.items())), flush=True)


if __name__ == "__main__":
    main()
