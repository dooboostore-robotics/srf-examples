"""진짜 사진으로 채점: score.py <모델 폴더> <낼 폴더> <묶음 폴더> ...    묶음은 photo_set.py 의 꼴. 여러 묶음을 하나로 합쳐 종류별로도 센다
  → 표를 찍고 <낼 폴더>/{scores.json, seen_<묶음>.jpg} (초록 맞음 · 빨강 종류가 틀림 · 노랑 점선 놓침 · 파랑 헛것)"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "ml/object-detect"), str(HERE)]
from cfg import BeltDetectorCfg  # noqa: E402  (다른 폴더의 자리도 알려 준다)
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from belt_score import BeltScore, overlap  # noqa: E402
from detector import Detector  # noqa: E402
from labels import load  # noqa: E402
from PIL import Image  # noqa: E402
from srf_gym.detect.score import match  # noqa: E402

THRESHOLD = 0.4


def spread(right, truths, groups):
    """맞힌 몫의 95 % 범위: 같은 영상 (묶음) 의 장은 닮았으니 묶음째 다시 뽑는다"""
    names, where = np.unique(groups, return_inverse=True)
    right, truths = np.bincount(where, right), np.bincount(where, truths)
    picks = np.random.default_rng(0).integers(0, len(names), (2000, len(names)))
    return [round(float(v), 3) for v in np.nanpercentile(right[picks].sum(1) / np.maximum(truths[picks].sum(1), 1), [2.5, 97.5])]


def table(rows, found, served, classes):
    score = BeltScore(rows, found, served, classes)
    ap, taken, out = score.ap()["classes"], score.taken_for(THRESHOLD), {}
    right, ghosts = np.zeros((len(rows), len(classes))), np.zeros(len(classes), int)  # 헛것: 아무 정답과도 겹치지 않는 답
    truths = np.array([np.bincount(row["cls"], minlength=len(classes)) for row in rows])
    for i, (row, f) in enumerate(zip(rows, score.served)):
        sure = f["score"] >= THRESHOLD
        for j, cls in zip(match(overlap(row, f)[sure], 0.5), f["cls"][sure]):
            if j < 0:
                ghosts[cls] += 1
            elif row["cls"][j] == cls:
                right[i, cls] += 1
    cameras = [row["camera"] for row in rows]
    groups = cameras if len(set(cameras)) > 1 else range(len(rows))
    for c, name in enumerate(classes):
        said = taken[name]
        if truths[:, c].any():
            out[name] = {"truths": int(truths[:, c].sum()), "right": said[name], "range": spread(right[:, c], truths[:, c], groups), "found_as_anything": sum(said.values()) - said["missed"], "ghosts": int(ghosts[c]),
                         "AP50": round(ap[name]["AP50"], 3), "taken_for": {k: v for k, v in said.items() if v}}
    out["every"] = {"truths": int(truths.sum()), "right": int(right.sum()), "range": spread(right.sum(1), truths.sum(1), groups), "found_as_anything": sum(v["found_as_anything"] for v in out.values()), "ghosts": int(ghosts.sum()), "AP50": None, "taken_for": {}}
    return out


def picture(rows, served, classes, path, across=4, most=24):
    tiles = []
    for row, f in list(zip(rows, served))[:: max(1, len(rows) // most)][:most]:
        image = cv2.convertScaleAbs(cv2.imread(row["image"]), alpha=1.4)
        sure = f["score"] >= THRESHOLD
        f = {k: v[sure] for k, v in f.items() if isinstance(v, np.ndarray)}
        got = match(overlap(row, f), 0.5)
        for j, box in enumerate(row["box"].astype(int).tolist()):
            if j not in got:
                cv2.rectangle(image, box[:2], box[2:], (0, 255, 255), 1)
        for j, cls, score, box in zip(got, f["cls"], f["score"], f["box"].astype(int).tolist()):
            color = (255, 120, 0) if j < 0 else (0, 220, 0) if row["cls"][j] == cls else (0, 0, 255)
            cv2.rectangle(image, box[:2], box[2:], color, 2)
            cv2.putText(image, f"{classes[cls]} {score:.2f}", (box[0] + 2, box[1] + 14), 0, 0.5, color, 2)
        tiles.append(cv2.resize(image, (480, 270)))
    tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % across)
    cv2.imwrite(str(path), np.vstack([np.hstack(tiles[i : i + across]) for i in range(0, len(tiles), across)]))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model"), parser.add_argument("out", type=Path), parser.add_argument("sets", nargs="+", type=Path)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    detector, every, scores = Detector(args.model, args.device), ([], [], []), {}
    classes = BeltDetectorCfg().classes
    assert list(detector.classes) == classes, detector.classes
    for folder in args.sets:
        rows, found, served = load(folder, classes), [], []
        for row in rows:
            with Image.open(row["image"]) as image:
                image = image.convert("RGB")
            found.append(detector.detect(image, threshold=0.001, top=100, every_class=True))
            served.append(detector.detect(image, threshold=0.1))
        scores[folder.name] = table(rows, found, served, classes)
        picture(rows, served, classes, args.out / f"seen_{folder.name}.jpg")
        for side, more in zip(every, (rows, found, served)):
            side += more
    if len(args.sets) > 1:
        scores["all"] = table(*every, classes)
    for name, kinds in scores.items():
        for kind, v in kinds.items():
            print(f"{name:18s} {kind:10s} right {v['right']}/{v['truths']} · found as anything {v['found_as_anything']} · 95 % {v['range']} · ghosts {v['ghosts']} · AP50 {v['AP50']} · {v['taken_for']}", flush=True)
    (args.out / "scores.json").write_text(json.dumps(scores))


if __name__ == "__main__":
    main()
