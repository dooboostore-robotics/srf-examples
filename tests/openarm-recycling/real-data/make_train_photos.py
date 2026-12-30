"""진짜 사진의 학습 그림: make_train_photos.py <받은 폴더> <목록의 자리 (…/more)> <시뮬의 train 폴더> <낼 폴더> [--whole 6000] [--pasted 6000]
  whole   그쪽 사진에서 벨트 카메라의 비율로 오린 자리
  pasted  시뮬의 벨트 위 물건을 사진에서 오린 것으로 덮은 것
시험 (make_belt_test.py · make_photo_test.py) 의 사진은 여기 없다"""
import argparse
import json
import random
import shutil
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402

from photos.coco_photos import axis_of  # noqa: E402
from photos.paste import Paste  # noqa: E402
from photos.photo_set import PhotoSet  # noqa: E402
from photos.scrap import Scrap  # noqa: E402
from photos.sources import PARTLY, training_photos  # noqa: E402
from photos.window import Window  # noqa: E402

SAME_PLACE = 150  # 한 묶음에서 종류마다 오린 것의 수: enhanced 는 스물몇 개의 물건을 수백 번 찍은 것이라 그대로 두면 그것만 배운다


def windows(there, photos, count, dice):
    """사진마다 고르게: 물건 하나를 골라 그것이 화면의 0.1 – 0.5 가 되게"""
    seen = Counter()
    for source, name, picture, things in photos:
        known = [t for t in things if t[0]]
        for k in range(count[source] if known else 0):
            kind, box, _ = dice.choice(known)
            long = max(box[2] - box[0], box[3] - box[1])
            width = min(max(long / dice.uniform(0.1, 0.5), 320), picture.shape[1] * 1.2)
            window = Window((box[0] + box[2]) / 2 - width * dice.uniform(0.25, 0.75), (box[1] + box[3]) / 2 - width * 9 / 16 * dice.uniform(0.25, 0.75), width)
            inside = unsure(window, things) if source in PARTLY else []
            for kind, box, rings in things:
                spot, left = window.box(box)
                if left > 0:
                    inside.append((kind or "other", spot, axis_of(rings), left if kind else 0.0))
            there.add(f"{source}_{there.count:06d}", source, window.cut(picture), inside)
            seen.update(f"{source} {k}" for k, _, _, left in inside if left >= 0.3)
    return seen


def unsure(window, things, side=40):
    """정답 상자 밖을 덮는 칸들: 거기는 배경이라고도 가르치지 않는다 (labels.py 의 hidden). 가려지는 것은 칸의 가운데 2/3 라 반씩 겹친다"""
    known = [window.box(box)[0] for kind, box, _ in things if kind and window.box(box)[1] >= 0.3]
    out = []
    for y in range(-side // 4, 360, side // 2):
        for x in range(-side // 4, 640, side // 2):
            cx, cy = x + side / 2, y + side / 2
            if not any(b[0] < cx < b[2] and b[1] < cy < b[3] for b in known):
                out.append(("other", [max(0, x), max(0, y), min(640, x + side), min(360, y + side)], None, 0.0))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("photos", type=Path), parser.add_argument("more", type=Path), parser.add_argument("belt", type=Path), parser.add_argument("out", type=Path)
    parser.add_argument("--whole", type=int, default=6000), parser.add_argument("--pasted", type=int, default=6000)
    args = parser.parse_args()
    dice = random.Random(1)
    many, seen, kept = Counter(), Counter(), {}
    for source, _, picture, things in training_photos(args.photos, args.more):  # 한 장씩: 모두 들면 13 GB 다
        many[source] += 1
        for kind, box, rings in things:
            scrap = Scrap.cut(kind, picture, box, rings)
            if scrap:
                seen[source, kind] += 1
                place = seen[source, kind] - 1 if seen[source, kind] <= SAME_PLACE else dice.randrange(seen[source, kind])  # 모두에서 고르게, 드는 것은 SAME_PLACE 개뿐
                if place < SAME_PLACE:
                    kept[source, kind, place] = scrap
    scraps = list(kept.values())
    print("photos", dict(many), "· scraps", dict(Counter(s.kind for s in scraps)), flush=True)

    shutil.rmtree(args.out / "whole", ignore_errors=True), shutil.rmtree(args.out / "pasted", ignore_errors=True)
    there = PhotoSet(args.out / "whole")
    print("whole", dict(windows(there, training_photos(args.photos, args.more), {s: max(1, round(args.whole / len(many) / n)) for s, n in many.items()}, dice)), there.count, flush=True)

    there, paste, seen = PhotoSet(args.out / "pasted"), Paste(scraps), Counter()
    lines = (args.belt / "labels.jsonl").read_text().splitlines()
    dice.shuffle(lines)
    for line in lines:
        if there.count == args.pasted:
            break
        label = json.loads(line)
        picture, things, placed = paste(cv2.imread(str(args.belt / label["image"])), cv2.imread(str(args.belt / label["mask"]), cv2.IMREAD_UNCHANGED), label["objects"], dice)
        if placed:
            there.add(f"{there.count:06d}", label["camera"]["name"], picture, things)
            seen.update(k for k, _, _, left in things if left >= 0.3)
    print("pasted", dict(seen), there.count, flush=True)


if __name__ == "__main__":
    main()
