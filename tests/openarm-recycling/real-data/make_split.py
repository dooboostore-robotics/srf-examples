"""배우는 것과 채점하는 것을 나눈다: make_split.py <목록의 자리 (…/more)> > photo_split.yaml    이미 나눈 것은 다시 나누지 않는다: 채점이 달라진다
  ai4waste  같은 영상의 장은 한쪽에만, 찍은 더미의 종류마다 30 %
  realdirt  벨트를 흘러가는 같은 물건이 보이는 장은 한쪽에만 (상자 안의 점이 같은 만큼 옮겨 갔으면 같은 물건)"""
import json
import random
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

KEPT = 0.3
SAME = 8  # 점의 수


def pick(groups, dice):
    """groups: {묶음: [이름]} → 30 % 가 넘을 때까지 묶음째"""
    order, want, out = sorted(groups), KEPT * sum(map(len, groups.values())), []
    dice.shuffle(order)
    for one in order:
        if len(out) >= want:
            break
        out += groups[one]
    return out


def same_things(rows, place):
    """→ {묶음: [이름]}"""
    orb, matcher, seen = cv2.ORB_create(800), cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True), []
    for row in rows:
        picture = cv2.imread(str(place / row["file"]), cv2.IMREAD_GRAYSCALE)
        mask = np.zeros(picture.shape, np.uint8)
        for one in row["objects"]:
            x, y, w, h = map(int, one["box"])
            mask[max(0, y) : y + h, max(0, x) : x + w] = 255
        picture, mask = (cv2.resize(p, None, fx=0.6, fy=0.6, interpolation=cv2.INTER_AREA) for p in (picture, mask))
        points, codes = orb.detectAndCompute(cv2.createCLAHE(3).apply(picture), (mask > 127).astype(np.uint8) * 255)
        seen.append((np.array([p.pt for p in points], np.float32).reshape(-1, 2), codes))
    root = list(range(len(rows)))

    def top(i):
        while root[i] != i:
            i = root[i]
        return i
    for i in range(len(rows)):
        for j in range(i):
            if top(i) == top(j) or seen[i][1] is None or seen[j][1] is None:
                continue
            pairs = [m for m in matcher.match(seen[i][1], seen[j][1]) if m.distance < 64]
            if len(pairs) < 5:
                continue
            move = np.array([seen[i][0][m.queryIdx] - seen[j][0][m.trainIdx] for m in pairs])
            near = (np.abs(move[:, None] - move[None]) < 6).all(2).sum(1).max()  # 벨트는 밀기만 한다: 옮긴 값이 같은 점의 수
            if near >= SAME:
                print("same", near, Path(rows[i]["file"]).stem, Path(rows[j]["file"]).stem, file=sys.stderr)
                root[top(i)] = top(j)
    groups = defaultdict(list)
    for i, row in enumerate(rows):
        groups[top(i)].append(Path(row["file"]).stem)
    return groups


def main(place: Path):
    dice, kept = random.Random(1), {}
    rows = [r for r in map(json.loads, (place / "open/ai4waste.jsonl").read_text().splitlines()) if not r["same_as"]]
    piles = defaultdict(lambda: defaultdict(list))
    for row in rows:
        piles[row["group"].split("|")[0]][row["group"]].append(Path(row["file"]).stem)
    kept["ai4waste"] = sorted(name for pile in sorted(piles) for name in pick(piles[pile], dice))
    rows = [r for r in map(json.loads, (place / "open/realdirt.jsonl").read_text().splitlines()) if not r["same_as"]]
    groups = same_things(rows, place)
    print("realdirt groups", sorted(map(len, groups.values()), reverse=True), file=sys.stderr)
    kept["realdirt"] = sorted(pick(groups, dice))
    print("# make_split.py 가 나눴다. 채점에만 쓰는 사진: 여기 없는 것은 배운다")
    for name, names in kept.items():
        print(f"{name}:\n" + "".join(f"  - {json.dumps(n)}\n" for n in names), end="")
        print(name, "kept", len(names), file=sys.stderr)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
