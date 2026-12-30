"""검출기의 학습 폴더에서 물건마다 한 장: make_crops.py <labels.jsonl 이 있는 폴더> <낼 폴더>    → crops.npy (n, KEPT, KEPT, 3) RGB · cls.npy · group.npy (0 시뮬 · 1 붙인 것 · 2 진짜 사진)"""
import sys
from pathlib import Path

from sorter_cfg import SorterCfg
import cv2
import numpy as np
from crop import crop
from labels import load

KEPT, WIDE = 144, 1.6  # 배울 때 흔들 만큼 넉넉히


def main():
    source, out = Path(sys.argv[1]), Path(sys.argv[2])
    rows = load(source, SorterCfg().classes)
    count = sum(len(row["cls"]) for row in rows)
    out.mkdir(parents=True, exist_ok=True)
    crops = np.lib.format.open_memmap(out / "crops.npy", "w+", np.uint8, (count, KEPT, KEPT, 3))
    at = 0
    for row in rows:
        if not len(row["cls"]):
            continue
        picture = cv2.imread(row["image"])[..., ::-1].copy()
        for box in row["box"]:
            crops[at] = crop(picture, box, KEPT, WIDE)
            at += 1
    crops.flush()
    np.save(out / "cls.npy", np.concatenate([row["cls"] for row in rows]).astype(np.int64))
    np.save(out / "group.npy", np.concatenate([np.full(len(row["cls"]), 1 if "/pasted/" in row["image"] else 2 if "/whole/" in row["image"] else 0) for row in rows]))
    print(out, count, "crops", flush=True)


if __name__ == "__main__":
    main()
