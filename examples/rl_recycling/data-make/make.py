#!/usr/bin/env python3
"""시뮬레이터로 검출기의 합성 데이터를 만든다: 그림 (JPEG 640x360, 손목 D435) + 정답 (labels.jsonl).

  make.py config/data.yaml                          → <out>/{train,val,test}/{images/, labels.jsonl} + sample.jpg
  make.py config/data.yaml --out DIR --count 24     묶음마다 24 장만 (끝까지 도는지 볼 때)

조각 (chunk) 마다: data_make (dataset.cpp + shake.cpp) 가 PNG 로 그림 → 렌즈 · 센서 · 압축을 입혀 JPEG 로 → PNG 지움.
끝난 조각은 <out>/<묶음>/part/*.jsonl 로 남아, 멈췄다 다시 부르면 남은 것만 만든다. 설정이 달라진 폴더에는 이어 쓰지 않는다.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parents[2] / "libs/srf-gym/src"))
from srf_gym.synthetic.photo import photo  # noqa: E402, F401 (test_make)
from srf_gym.synthetic.picture_set import PictureSet, seeds  # noqa: E402, F401


class RecyclingPictures(PictureSet):
    def draw(self, split, raw, count, seed):
        done = subprocess.run([HERE / "build/data_make", self.path, "--out", raw, "--count", str(count), "--seed", str(seed)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
                              env=os.environ | {"RL_RECYCLING_SOFT_ITEMS": "1" if self.config["scene"].get("soft") else "0"})  # 켜면 보통 물품의 30 % 가 가볍게 눌려 나온다 (껍질을 짜느라 장마다 40 % 느리다)
        if done.returncode:
            raise RuntimeError(f"data_make: {done.stderr[-2000:]}")

    def label(self, label):
        return {k: label[k] for k in ("image", "sensor", "width", "height", "camera", "robot", "scene", "objects", "markers")}


def sample(folder, path, columns=4, rows=4):
    """앞의 그림들에 정답을 그린 격자 (녹색 물품 · 주황 박스 · 파랑 수거함 · 태그)."""
    labels = [json.loads(line) for line in (folder / "labels.jsonl").open(encoding="utf-8")]
    labels = [x for x in labels if any(o["visible"] for o in x["objects"])][:columns * rows]
    sheet = np.zeros((rows * 360, columns * 640, 3), np.uint8)
    for k, label in enumerate(labels):
        image = cv2.imread(str(folder / label["image"]))
        for o in label["objects"]:
            if o["visible"] and o["visible_ratio"] >= 0.3:
                color = (0, 160, 255) if o["category"] == "obstacle" else (0, 255, 0)
                cv2.polylines(image, [np.array(o["polygon"], np.int32)], True, color, 1)
                cv2.rectangle(image, tuple(o["bbox"][:2]), tuple(o["bbox"][2:]), color, 2)
                cv2.putText(image, f"{o['variant'].split('/')[1][:18]} {o['visible_ratio']:.2f}", (o["bbox"][0] + 2, max(o["bbox"][1] - 4, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
        for m in label["markers"]:
            if m["name"].startswith(("bin_", "tag_")) and m["in_view"] and m["bbox"] and m["visible_ratio"] >= 0.3:
                cv2.rectangle(image, tuple(m["bbox"][:2]), tuple(m["bbox"][2:]), (255, 120, 0), 1)
                cv2.putText(image, m["name"], (m["bbox"][0] + 2, m["bbox"][1] + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 120, 0), 1)
        y, x = k // columns * 360, k % columns * 640
        sheet[y:y + 360, x:x + 640] = image
    cv2.imwrite(str(path), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("config", type=Path)
    parser.add_argument("--out", type=Path, help="설정의 out 대신")
    parser.add_argument("--count", type=int, help="묶음마다 이만큼만")
    parser.add_argument("--jobs", type=int, help="설정의 jobs 대신")
    args = parser.parse_args()
    pictures = RecyclingPictures(args.config, args.out, args.count, args.jobs)
    pictures.make()
    sample(pictures.out / "train", pictures.out / "sample.jpg")
    print(f"[data-make] 견본 {pictures.out / 'sample.jpg'}", flush=True)


if __name__ == "__main__":
    main()
