"""벨트를 흘러가는 것이 아닌 진짜 사진의 시험: make_photo_test.py <받은 폴더> <낼 폴더> [enhanced bower ai4waste realdirt]
  enhanced  흰 떨림판 위의 쓰레기 (학습에 쓰는 것과 다른 물건으로 찍은 그쪽의 시험 100 장), 위아래 두 장으로 오린다
  bower     폰으로 찍은 포장 1–몇 개. 통째로 시험이다: 학습에 쓰지 않는다
  ai4waste  선별장에 쌓인 더미를 가까이 위에서 찍은 세로 사진, 위에서 아래로 세 장. <받은 폴더> 는 목록의 자리 (…/more). photo_split.yaml 이 남긴 영상만
  realdirt  러시아 선별장의 벨트. 정답이 없는 물건이 많다: 찾은 몫만 믿고 헛것은 믿지 않는다. photo_split.yaml 이 남긴 장만"""
import argparse
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pyarrow.parquet as parquet  # noqa: E402
import yaml  # noqa: E402

from photos.coco_photos import CocoPhotos, axis_of  # noqa: E402
from photos.kinds import ENHANCED, bower  # noqa: E402
from photos.listed_photos import ListedPhotos  # noqa: E402
from photos.photo_set import PhotoSet  # noqa: E402
from photos.sources import SPLIT  # noqa: E402
from photos.window import Window  # noqa: E402

FULL = "enhanced_test/test images/annotated/COCO_format/waste_segmentation_testset_full_unpreprocessed/instances_default.json"


def fresh(folder):
    shutil.rmtree(folder, ignore_errors=True)
    return PhotoSet(folder)


def seen_in(window, things):
    out = []
    for kind, box, rings in things:
        inside, left = window.box(box)
        if left > 0:
            out.append((kind or "other", inside, axis_of(rings), left if kind and left > 0.6 else 0.0))
    return out


def make_enhanced(photos, out):
    there = fresh(out / "enhanced")
    for name, picture, things in CocoPhotos(photos / FULL, ENHANCED, photos / "enhanced_test/test images/unannotated and unpreprocessed"):
        h, w = picture.shape[:2]
        for half, y in (("top", 0), ("low", h - w * 9 / 16)):
            window = Window(0, y, w)
            there.add(f"{Path(name).stem}_{half}", "enhanced", window.cut(picture), seen_in(window, things))
    print("enhanced", there.count, flush=True)


def make_bower(photos, out):
    rows = {}
    for row in parquet.read_table(photos / "files/bower.parquet").to_pylist():
        rows.setdefault(row["image_id"], []).append(row)
    there = fresh(out / "bower")
    for name, one in sorted(rows.items()):
        kinds = [bower(r["object"], r["material"]) for r in one]
        if not any(kinds):
            continue
        picture = cv2.imdecode(np.frombuffer(one[0]["image"]["bytes"], np.uint8), cv2.IMREAD_COLOR)
        boxes = np.array([[r["x1"], r["y1"], r["x2"], r["y2"]] for r in one], float)
        if boxes.max() <= 1.5:
            boxes *= np.tile(picture.shape[1::-1], 2)
        window = Window.whole(picture)
        there.add(f"{there.count:04d}", "bower", window.cut(picture), seen_in(window, [(k, b, []) for k, b in zip(kinds, boxes.tolist())]))
    print("bower", there.count, flush=True)


def make_ai4waste(more, out):
    there = fresh(out / "ai4waste")
    listed = ListedPhotos(more / "open/ai4waste.jsonl", kept("ai4waste"))
    groups = {listed.name(row): row["group"] for row in listed.rows}
    for name, picture, things in listed:
        h, w = picture.shape[:2]
        many = max(1, int(h // (w * 9 / 16)))
        for k in range(many):
            window = Window(0, (h - many * w * 9 / 16) / 2 + k * w * 9 / 16, w)
            there.add(f"{name}_{k}", groups[name], window.cut(picture), seen_in(window, things))
    print("ai4waste", there.count, "pictures of", len(set(groups.values())), "videos", flush=True)


def make_realdirt(more, out):
    there = fresh(out / "realdirt")
    for name, picture, things in ListedPhotos(more / "open/realdirt.jsonl", kept("realdirt")):
        window = Window.whole(picture)
        there.add(name, "realdirt", window.cut(picture), seen_in(window, things))
    print("realdirt", there.count, flush=True)


def kept(name):
    return set(yaml.safe_load(SPLIT.read_text())[name])


SETS = {"enhanced": make_enhanced, "bower": make_bower, "ai4waste": make_ai4waste, "realdirt": make_realdirt}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("photos", type=Path), parser.add_argument("out", type=Path), parser.add_argument("sets", nargs="*", default=list(SETS))
    args = parser.parse_args()
    for name in args.sets:
        SETS[name](args.photos, args.out)


if __name__ == "__main__":
    main()
