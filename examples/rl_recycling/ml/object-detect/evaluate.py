#!/usr/bin/env python3
"""같은 test 묶음 · 같은 자로 검출기들을 잰다 (우리 것 · obb_40k). 모델은 모두 ONNX 로, 서버와 같은 코드 (object-detector-server/detector.py) 로 돌린다.

  evaluate.py <모델 폴더>… [--only new] [--limit N] [--speed] [--out 폴더]   묶음은 detector_cfg.py 의 tests → 표를 찍고 <out>/scores.json

  mAP50 · mAP50-95  종류마다 AP (COCO 101 점) 의 평균. 똑바른 상자 (object-detector 가 쓰는 bbox) 와 회전 상자 둘 다.
                    점수 문턱 0.001 · 100 개까지 · 한 자리에 종류마다. 회전 상자의 정답은 obb_40k 를 가르친 식 (corners_of) 으로 만든다
  물품 셋           대표 숫자 (by_kind). 찌그러짐 · 맛을 모으고 수거함 · 박스 · 태그를 뺀 can · pet · paper: 미션과 검출 앱은 crushed 를 안 쓴다
  0.4 에서          미션이 보는 답 (서버와 같다) 의 정밀도 · 재현율, 멀리 · 작게 · 가려진 · 잘린 것의 재현율, 긴 축 각도 오차,
                    그리퍼를 물건으로 잘못 본 수 (헛것의 상자 반 넘게가 그리퍼 자리)
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from data import CLASSES, labels_of, load
from detector_cfg import HERE, load_cfg
from srf_gym.detect.answers import Answers
from srf_gym.detect.score import average_precision, match, mean_ap, summary  # noqa: F401 (test_detect)

sys.path.append(str(HERE.parents[1] / "object-detector-server"))
from detector import Detector, apart, box_iou, devices, rectangle  # noqa: E402

ASPECT = 0.45  # 회전 상자를 풀 수 없을 때 폭 / 길이


def corners_of(box, angle):
    """똑바른 상자 (px) 와 긴 축 (rad, nan = 방향 없음) → 그 상자에 꼭 맞는 회전 상자. obb_40k 의 정답을 만든 식 (recycling-ws/ml/yolo-obb/convert.py)."""
    x0, y0, x1, y1 = (float(v) for v in box)
    if math.isnan(angle):
        return rectangle((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.0)
    w, h, c, s = x1 - x0, y1 - y0, abs(math.cos(angle)), abs(math.sin(angle))
    length = width = 0.0
    if abs(c * c - s * s) > 0.3:  # 45° 가까이는 풀 수 없다
        length, width = (c * w - s * h) / (c * c - s * s), (c * h - s * w) / (c * c - s * s)
    if length <= 0 or width <= 0 or width > 1.05 * length:
        length = max(w / (c + ASPECT * s), h / (s + ASPECT * c))
        width = ASPECT * length
    return rectangle((x0 + x1) / 2, (y0 + y1) / 2, length, width, angle)


def corners(boxes, angles, size=None):
    """size (폭, 높이) 를 주면 화면 밖을 자르고 다시 두른다: obb_40k 를 가르친 정답이 그렇다 (잘린 꼭짓점 → 가장 작은 회전 상자)."""
    out = np.array([corners_of(b, a) for b, a in zip(boxes, angles)], np.float32).reshape(-1, 4, 2)
    if size:
        inside = out.clip(0, np.array(size, np.float32))
        for i in np.flatnonzero((inside != out).any((1, 2))):
            out[i] = cv2.boxPoints(cv2.minAreaRect(inside[i]))
    return out


def gripper_mask(size):
    """늘 보이는 그리퍼의 자리 (높이, 폭) 0/1"""
    mask = np.zeros((size[1], size[0]), np.uint8)
    for polygon in json.loads((HERE / "gripper.json").read_text(encoding="utf-8"))["polygons"]:
        cv2.fillPoly(mask, [(np.array(polygon) * size / 1000).astype(np.int32)], 1)
    return mask


def rotated_iou(a, b, touching):
    """(n, 4, 2) · (m, 4, 2) → (n, m). 똑바른 상자가 안 닿는 짝은 0."""
    out = np.zeros((len(a), len(b)))
    for i, j in zip(*np.nonzero(touching)):
        inter = cv2.intersectConvexConvex(a[i], b[j])[0]
        out[i, j] = inter / max(cv2.contourArea(a[i]) + cv2.contourArea(b[j]) - inter, 1e-9)
    return out


def overlaps(row, f):
    """똑바른 상자와 회전 상자의 IoU. 회전 상자는 종류가 같고 똑바른 상자가 닿는 짝만"""
    turned = f["corners"] if "corners" in f else corners(f["box"], np.where(f["confidence"] >= 0.5, f["angle"], math.nan))
    iou = box_iou(f["box"], row["box"])
    return {"box": iou, "rotated": rotated_iou(turned, corners(row["box"], row["angle"], row["size"]), (iou > 0) & (f["cls"][:, None] == row["cls"][None]))}


KIND = {c: next(i for i, n in enumerate(CLASSES) if n.split("/")[0] == name.split("/")[0]) if name.split("/")[0] in ("can", "pet", "paper") else c for c, name in enumerate(CLASSES)}


ITEMS = sorted({KIND[c] for c, name in enumerate(CLASSES) if name.split("/")[0] in ("can", "pet", "paper")})


def by_kind(found):
    """찌그러짐 · 맛을 모아 미션이 쓰는 종류 (can · pet · paper) 로. 모으면 같은 자리에 둘이 생겨 하나만 남긴다."""
    out = found | {"cls": np.array([KIND[c] for c in found["cls"]], int)}
    keep = apart(out["box"], (box_iou(out["box"], out["box"]) > 0.5) & (out["cls"][:, None] == out["cls"][None]), len(out["cls"]))
    return {k: v[keep] for k, v in out.items()}


def fair(row, found):
    """진짜 사진: 라벨할 수 있었던 것만 잰다. 찌그러짐 · 맛은 눈으로 애매해 종류로 모으고, 태그 · 애매하다고 적은 자리 (ignore) 의 답은 뺀다. ignore_bins 는 수거함 답만."""
    if "ignore" not in row:
        return found
    kind = np.array([CLASSES[c].split("/")[0] for c in found["cls"]], object)
    box = found["box"]

    def inside(areas):  # 답의 절반 넘게가 그 자리들 중 하나에 든다
        lo, hi = np.maximum(box[:, None, :2], areas[None, :, :2]), np.minimum(box[:, None, 2:], areas[None, :, 2:])
        return (np.clip(hi - lo, 0, None).prod(-1) > 0.5 * (box[:, 2:] - box[:, :2]).prod(1)[:, None]).any(1)
    use = np.flatnonzero((kind != "tag") & ~inside(row["ignore"]) & ~((kind == "bin") & inside(row["ignore_bins"])))
    return by_kind({k: v[use] for k, v in found.items()})


def score(rows, found, served):
    """rows: data.load 의 정답 · found: 영상마다 Detector.detect 의 답 (낮은 문턱, every_class) · served: 서버가 내는 답."""
    out = {"images": len(rows)} | summary(*mean_ap(rows, found, len(CLASSES), overlaps), CLASSES)
    answers = Answers(rows, served, lambda row, f: box_iou(f["box"], row["box"]))
    on_gripper, masks = 0, {}
    for k, i in answers.false():
        mask = masks.setdefault(rows[k]["size"], gripper_mask(rows[k]["size"]))
        x0, y0, x1, y1 = np.round(served[k]["box"][i]).astype(int)
        on_gripper += mask[y0:max(y1, y0 + 1), x0:max(x1, x0 + 1)].mean() > 0.5
    out["at_threshold"] = answers.at_threshold() | {"false_on_gripper": int(on_gripper)}
    distance, area, visible, truncated, held = (answers.truths(name) for name in ("distance", "area", "visible", "truncated", "held"))
    rate = answers.recall
    out["slices"] = {"멀리 (1 m 넘게)": rate(distance > 1.0), "가까이 (0.3 m 안)": rate(distance < 0.3), "작게 (32x32 px 안)": rate(area < 32 ** 2),
                     "가려진 것 (30~70 % 보임)": rate(visible < 0.7), "화면 끝에 잘린 것": rate(truncated), "그리퍼가 쥔 것": rate(held), "통째로 보이는 것": rate((visible >= 0.95) & ~truncated)}
    out["angle"] = answers.angle([c for c, name in enumerate(CLASSES) if name.split("/")[0] in ("can", "pet", "paper")])
    return out


def score_items(rows, found, served):
    """대표 숫자: 종류로 모은 물품 셋만 (수거함 · 박스 · 태그는 정답과 답에서 모두 뺀다)."""
    def items(things):
        use = np.isin(things["cls"], ITEMS)
        return things | {k: v[use] for k, v in things.items() if isinstance(v, np.ndarray) and not k.startswith("ignore")}
    rows = [items(r | {"cls": np.array([KIND[c] for c in r["cls"]], int)}) for r in rows]
    s = score(rows, *([items(by_kind(f)) for f in answers] for answers in (found, served)))
    return s | {"classes": {name.split("/")[0]: v for name, v in s["classes"].items()}}


def speed(folder, device, image, n=50):
    """영상 한 장이 답이 되기까지 (줄이기 · 망 · 풀기), ms."""
    detector, times = Detector(folder, device), []
    for _ in range(n + 5):
        start = time.perf_counter()
        detector.answer(image)
        times.append((time.perf_counter() - start) * 1000)
    return {"provider": detector.provider, "median_ms": float(np.median(times[5:])), "p90_ms": float(np.percentile(times[5:], 90))}


def rgb(path):
    with Image.open(path) as image:
        return image.convert("RGB")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("models", nargs="+", type=Path, help="모델 폴더 (detector.onnx + classes.json)")
    parser.add_argument("--only", help="이 묶음만")
    parser.add_argument("--limit", type=int, default=0, help="묶음마다 앞의 N 장만")
    parser.add_argument("--device", default="auto", choices=devices.CHOICES)
    parser.add_argument("--speed", action="store_true", help="한 장 걸리는 시간도 (CPU 와 GPU)")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    result = {}
    for name, (folder, head) in load_cfg().tests.items():
        if args.only not in (None, name):
            continue
        if not labels_of(folder).exists():
            print(f"[evaluate] {name}: 없음 ({folder})")
            continue
        rows = load(folder, head, args.limit)
        for model in args.models:
            detector, found, served = Detector(model, args.device, threads=4), [], []
            for row in rows:
                image = rgb(row["image"])
                found.append(fair(row, detector.detect(image, threshold=0.001, top=100, every_class=True)))
                served.append(fair(row, detector.detect(image)))
            s = score(rows, found, served)
            s["by_kind"] = kinds = score_items(rows, found, served)
            result.setdefault(name, {})[detector.name] = s
            if args.speed:
                s["speed"] = {d: speed(model, d, rgb(rows[0]["image"])) for d in ("cpu", "cuda")}
            print(f"[evaluate] {name} · {detector.name} ({detector.provider}): {s['images']} 장 | 물품 셋 ({kinds['truths']}) mAP50 {kinds['box']['mAP50']:.3f} mAP50-95 {kinds['box']['mAP50-95']:.3f} 정밀도 {kinds['at_threshold']['precision']:.3f} 재현율 {kinds['at_threshold']['recall']:.3f} | "
                  f"17 종류 ({s['truths']}) 상자 {s['box']['mAP50']:.3f} {s['box']['mAP50-95']:.3f} 회전 {s['rotated']['mAP50']:.3f} {s['rotated']['mAP50-95']:.3f}", flush=True)
            print(json.dumps({k: s[k] for k in ("by_kind", "at_threshold", "slices", "angle", "speed") if k in s}, ensure_ascii=False), flush=True)
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        (args.out / "scores.json").write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
