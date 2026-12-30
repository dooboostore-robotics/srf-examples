"""학습에 쓰는 진짜 사진: (묶음, 이름, 사진, [(종류, 상자, 윤곽)]). 채점에만 쓰는 것 (photo_split.yaml) 은 여기 없다"""
from pathlib import Path

import cv2
import yaml

from photos.coco_photos import CocoPhotos
from photos.kinds import ENHANCED, TACO
from photos.listed_photos import ListedPhotos

SPLIT = Path(__file__).resolve().parents[1] / "photo_split.yaml"
LONG = 1600  # 이보다 큰 사진은 줄여 든다
PARTLY = ("realdirt", "ai4waste", "enhanced")  # 정답이 빠진 물건이 많다: 정답 상자 안만 가르친다
COCO = {"enhanced": ("enhanced_photos", "**/instances_default.json", ENHANCED), "taco": ("taco", "**/annotations.json", TACO)}


def training_photos(photos: Path, more: Path):
    split = yaml.safe_load(SPLIT.read_text())
    sets = {}
    for source, (place, labels, kinds) in COCO.items():
        if (photos / place).exists():
            sets[source] = CocoPhotos(min((photos / place).glob(labels), key=lambda p: len(p.parts)), kinds)  # taco 는 묶음마다의 것도 있다: 맨 위의 것이 전부
        else:
            print(source, "is not there: skipped")
    sets["ai4waste"] = ListedPhotos(more / "open/ai4waste.jsonl", without=set(split["ai4waste"]))
    sets["realdirt"] = ListedPhotos(more / "open/realdirt.jsonl", without=set(split["realdirt"]))
    sets["malaysia"] = ListedPhotos(more / "open/malaysia_mta.jsonl", drop=split["malaysia_not_paper"])
    for source, there in sets.items():
        for name, picture, things in there:
            if name in split.get(f"{source}_left_out", ()):
                continue
            yield source, name, *smaller(picture, things)


def smaller(picture, things):
    scale = LONG / max(picture.shape[:2])
    if scale >= 1:
        return picture, things
    return cv2.resize(picture, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA), [(kind, tuple(v * scale for v in box), [(r * scale).astype("float32") for r in rings]) for kind, box, rings in things]
