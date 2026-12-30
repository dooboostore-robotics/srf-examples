"""목록 (사진 하나에 한 줄: file · w · h · group · same_as · objects [kind, box (x, y, 너비, 높이), outline]) 으로 받은 사진 → (이름, 사진, [(종류, 상자, 윤곽)])"""
import json
from pathlib import Path

import cv2
import numpy as np


class ListedPhotos:
    def __init__(self, listed: Path, names=None, without=(), drop=()):
        """listed: <자리>/open/<묶음>.jsonl · names: 이것만 · without: 이것은 빼고 · drop: 종류를 믿지 않는 물건 ("이름#차례")"""
        self.place, self.drop = listed.parents[1], set(drop)
        rows = [json.loads(line) for line in listed.read_text().splitlines()]
        self.rows = [r for r in rows if not r["same_as"] and (names is None or self.name(r) in names) and self.name(r) not in without]

    @staticmethod
    def name(row):
        return Path(row["file"]).stem

    def __iter__(self):
        for row in self.rows:
            name = self.name(row)
            picture = cv2.imread(str(self.place / row["file"]), cv2.IMREAD_COLOR | (0 if row["exif_turned"] else cv2.IMREAD_IGNORE_ORIENTATION))
            assert picture is not None and picture.shape[:2] == (row["h"], row["w"]), row["file"]
            things = []
            for k, one in enumerate(row["objects"]):
                x, y, w, h = one["box"]
                rings = [np.array(r, np.float32).reshape(-1, 2) for r in one["outline"] or []]
                things.append((None if f"{name}#{k}" in self.drop else one["kind"], (x, y, x + w, y + h), rings))
            yield name, picture, things
