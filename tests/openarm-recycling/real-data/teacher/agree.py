"""사람의 상자에 선생의 종류별 점수를 붙인다: agree.py <섞은 학습 폴더> <진짜 사진 폴더> <see.py 의 파일> <낼 폴더>    상자는 더하지도 빼지도 않고 장의 차례도 그대로
선생이 같은 자리 (IoU 0.5) 에서 사람과 다른 종류를 가장 높게 매겼으면 붙이지 않는다: 거기는 사람의 답만 배운다. 배울 때는 w_teacher=1.0"""
import json
import sys
from collections import Counter
from pathlib import Path

import teacher  # noqa: F401  (자리)
from cfg import BeltDetectorCfg
from detector import box_iou
import numpy as np


def agree(objects, boxes, scores, classes):
    """objects 에 "teacher" 를 붙인다 → {"agreed", "against", "unseen"} 의 수"""
    count = Counter()
    for o in objects:
        near = box_iou(np.array(boxes), np.array([o["bbox"]]))[:, 0] if boxes else np.zeros(0)
        if not len(near) or near.max() < 0.5:
            count["unseen"] += 1
        elif classes[int(np.argmax(scores[int(near.argmax())]))] != o["variant"]:
            count["against"] += 1
        else:
            o["teacher"] = scores[int(near.argmax())]
            count["agreed"] += 1
    return count


def main():
    mixed, photos, seen, out = Path(sys.argv[1]), Path(sys.argv[2]).resolve(), Path(sys.argv[3]), Path(sys.argv[4])
    said = {str(photos / s["image"]): s for s in map(json.loads, seen.read_text().splitlines())}
    classes, count, met = BeltDetectorCfg().classes, Counter(), 0
    out.mkdir(parents=True, exist_ok=True)
    with (mixed / "labels.jsonl").open() as lines, (out / "labels.jsonl").open("w") as to:
        for line in lines:
            row = json.loads(line)
            if row["image"] in said:
                met += 1
                count.update(agree([o for o in row["objects"] if o["visible_ratio"] >= 0.3], said[row["image"]]["box"], said[row["image"]]["p"], classes))
            to.write(json.dumps(row) + "\n")
    assert met == len(said), f"{met} of {len(said)} photos are in {mixed}"
    print("photos", met, dict(count), flush=True)


if __name__ == "__main__":
    main()
