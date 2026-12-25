#!/usr/bin/env python3
"""시뮬레이터로 검출기의 합성 데이터를 만든다: 그림 (JPEG 640x360, 손목 D435) + 정답 (labels.jsonl).

  make.py config/data.yaml                          → <out>/{train,val,test}/{images/, labels.jsonl} + sample.jpg
  make.py config/data.yaml --out DIR --count 24     묶음마다 24 장만 (끝까지 도는지 볼 때)

조각 (chunk) 마다: data_make (dataset.cpp + shake.cpp) 가 PNG 로 그림 → 렌즈 · 센서 · 압축을 입혀 JPEG 로 → PNG 지움.
끝난 조각은 <out>/<묶음>/part/*.jsonl 로 남아, 멈췄다 다시 부르면 남은 것만 만든다. 설정이 달라진 폴더에는 이어 쓰지 않는다.
"""
import argparse
import io
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import yaml
from PIL import Image

HERE = Path(__file__).resolve().parent


def photo(rgb, config, rng):
    """깨끗한 그림 → 실물 카메라처럼: 초점 흐림 · 움직임 흐림 · 잡음 · JPEG. → (바이트, 품질). 좌표는 바뀌지 않는다."""
    x = rgb.astype(np.float32) / 255.0
    sigma = rng.uniform(*config["defocus"])
    if sigma > 0.2:
        x = cv2.GaussianBlur(x, (0, 0), sigma)
    if rng.random() < config["motion"]["chance"]:
        length, turn = rng.uniform(*config["motion"]["length"]), rng.uniform(0, np.pi)
        size = int(np.ceil(length)) // 2 * 2 + 3
        kernel, c = np.zeros((size, size), np.float32), (size - 1) / 2
        for t in np.linspace(-length / 2, length / 2, 4 * size):
            kernel[int(round(c + t * np.sin(turn))), int(round(c + t * np.cos(turn)))] += 1
        x = cv2.filter2D(x, -1, kernel / kernel.sum())
    shot, read = rng.uniform(*config["noise"]["shot"]), rng.uniform(*config["noise"]["read"])
    x = x + rng.standard_normal(x.shape, np.float32) * np.sqrt(shot ** 2 * np.clip(x, 0, 1) + read ** 2)
    out, quality = io.BytesIO(), int(rng.integers(config["jpeg"][0], config["jpeg"][1] + 1))
    Image.fromarray((np.clip(x, 0, 1) * 255 + 0.5).astype(np.uint8)).save(out, "JPEG", quality=quality)
    return out.getvalue(), quality


def seeds(config, count=None):
    """묶음마다 생성기에 줄 씨의 범위. 겹치면 같은 장면이 학습과 시험에 다 들어가니 만들기 전에 멈춘다."""
    out = {split: range(config["seed"][split], config["seed"][split] + -(-(count or n) // config["chunk"])) for split, n in config["count"].items()}
    for a in out:
        for b in out:
            if a < b and max(out[a].start, out[b].start) < min(out[a].stop, out[b].stop):
                raise ValueError(f"씨가 겹친다: {a} {out[a]} · {b} {out[b]}")
    return out


def make_chunk(config_path, config, folder, index, count, seed):
    """조각 하나 → <folder>/images/<조각>_*.jpg 와 <folder>/part/<조각>.jsonl. 이미 있으면 건너뛴다."""
    part = folder / "part" / f"{index:04d}.jsonl"
    if part.exists():
        return
    if shutil.disk_usage(folder).free < config["keep_free_gb"] * 1e9:
        raise RuntimeError(f"디스크 여유가 {config['keep_free_gb']} GB 아래다. 만든 것은 {folder} 에 남아 있다")
    raw = folder / "part" / f"{index:04d}.raw"
    shutil.rmtree(raw, ignore_errors=True)
    done = subprocess.run([HERE / "build/data_make", config_path, "--out", raw, "--count", str(count), "--seed", str(seed)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
                          env=os.environ | {"RL_RECYCLING_SOFT_ITEMS": "1" if config["scene"].get("soft") else "0"})  # 켜면 보통 물품의 30 % 가 가볍게 눌려 나온다 (껍질을 짜느라 장마다 40 % 느리다)
    if done.returncode:
        raise RuntimeError(f"data_make: {done.stderr[-2000:]}")
    lines = []
    for line in (raw / "labels.jsonl").read_text(encoding="utf-8").splitlines():
        label = json.loads(line)
        with Image.open(raw / label["image"]) as image:
            data, quality = photo(np.asarray(image.convert("RGB")), config["photo"], np.random.default_rng(label["scene"]["seed"]))
        label = {k: label[k] for k in ("image", "sensor", "width", "height", "camera", "robot", "scene", "objects", "markers")} | {"jpeg_quality": quality}
        label["image"] = f"images/{index:04d}_{Path(label['image']).stem}.jpg"
        (folder / label["image"]).write_bytes(data)
        lines.append(json.dumps(label, ensure_ascii=False) + "\n")
    shutil.rmtree(raw)
    part.with_suffix(".tmp").write_text("".join(lines), encoding="utf-8")
    part.with_suffix(".tmp").rename(part)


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
    text = args.config.read_text(encoding="utf-8")
    config = yaml.safe_load(text)
    out = args.out or (args.config.parent / config["out"]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    used, chunk = out / "data.yaml", config["chunk"]
    if used.exists() and used.read_text(encoding="utf-8") != text:
        sys.exit(f"{out} 은 다른 설정으로 만든 것이다: --out 이나 설정의 out 을 새 폴더로")
    used.write_text(text, encoding="utf-8")
    spans = seeds(config, args.count)
    for split, count in config["count"].items():
        folder, count = out / split, args.count or count
        (folder / "images").mkdir(parents=True, exist_ok=True)
        (folder / "part").mkdir(exist_ok=True)
        with ThreadPoolExecutor(args.jobs or config["jobs"]) as pool:
            jobs = [pool.submit(make_chunk, args.config, config, folder, i, min(chunk, count - i * chunk), seed) for i, seed in enumerate(spans[split])]
            try:
                for n, job in enumerate(jobs, 1):
                    job.result()
                    if n % 20 == 0 or n == len(jobs):
                        print(f"[data-make] {time.strftime('%H:%M:%S')} {split} 조각 {n}/{len(jobs)}", flush=True)
            except BaseException:
                pool.shutdown(cancel_futures=True)
                raise
        parts = [folder / "part" / f"{i:04d}.jsonl" for i in range(len(jobs))]
        (folder / "labels.jsonl").write_text("".join(p.read_text(encoding="utf-8") for p in parts), encoding="utf-8")
        size = sum(f.stat().st_size for f in (folder / "images").iterdir())
        print(f"[data-make] {split}: {len(list((folder / 'images').iterdir()))} 장, {size / 1e6:.0f} MB → {folder}", flush=True)
    sample(out / "train", out / "sample.jpg")
    print(f"[data-make] 견본 {out / 'sample.jpg'}", flush=True)


if __name__ == "__main__":
    main()
