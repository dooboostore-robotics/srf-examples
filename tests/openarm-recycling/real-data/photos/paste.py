"""벨트의 시뮬 그림에서 온전히 보이는 물건을 진짜 사진에서 오린 것으로 덮는다. 자리 · 크기 · 빛은 그 물건의 것을 따른다"""
import random

import cv2
import numpy as np

from photos.scrap import Scrap


class Paste:
    def __init__(self, scraps: list[Scrap], share=0.6):
        self.kinds, self.share = {}, share
        for scrap in scraps:
            self.kinds.setdefault(scrap.kind, []).append(scrap)

    def __call__(self, picture, mask, objects, dice: random.Random):
        """mask: 화소마다 물건의 번호 (objects 의 차례 + 1). → (그림, [(종류, 상자, 긴 축, 보이는 몫)], 붙인 수)"""
        picture, mask = picture.astype(np.float32), mask.copy()
        before = np.bincount(mask.ravel(), minlength=len(objects) + 1)
        out = [[o["variant"], o["bbox"], o["axis_deg"], o["visible_ratio"] if o["visible"] else 0.0] for o in objects]
        placed, names = [], sorted(self.kinds)
        weights = [min(300, len(self.kinds[name])) for name in names]  # 몇 개뿐인 종류의 같은 물건만 되풀이하지 않게
        for i, o in enumerate(objects):
            x0, y0, x1, y1 = o["bbox"]
            if o["truncated"] or o["visible_ratio"] < 0.6 or max(x1 - x0, y1 - y0) < 24 or dice.random() > self.share:
                continue
            scrap = dice.choice(self.kinds[dice.choices(names, weights)[0]])
            new = self.put(picture, mask, scrap, ((x0 + x1) / 2, (y0 + y1) / 2), max(x1 - x0, y1 - y0) * dice.uniform(0.9, 1.3), 200 + len(placed), dice)
            if new:
                out[i][3] = 0.0  # 밑에 깔린 것: 비어져 나온 데는 배경이라고도 하지 않는다
                placed.append(new)
        after = np.bincount(mask.ravel(), minlength=256)
        for i, one in enumerate(out):
            if one[3] > 0 and before[i + 1]:
                one[3] *= after[i + 1] / before[i + 1]
        for k, (kind, box, axis, area) in enumerate(placed):
            out.append([kind, box, axis, float(after[200 + k] / area)])
        return np.clip(picture, 0, 255).astype(np.uint8), [tuple(o) for o in out], len(placed)

    @staticmethod
    def put(picture, mask, scrap, middle, long, number, dice):
        part, cover, axis = scrap.turned(dice.uniform(0, 360), long)
        h, w = cover.shape
        x, y = round(middle[0] - w / 2), round(middle[1] - h / 2)
        if h < 8 or w < 8 or x < 1 or y < 1 or x + w > picture.shape[1] - 1 or y + h > picture.shape[0] - 1:
            return None
        solid = cover > 0.5
        under = picture[y : y + h, x : x + w]
        # 빛: 그 물건이 있던 자리의 밝은 쪽에 맞춘다 (사진은 대개 이 그림보다 밝다)
        gain = np.clip((np.percentile(under.mean(2), 90) + 25) / max(np.percentile(part.mean(2)[solid], 80), 1), 0.35, 1.1) * dice.uniform(0.8, 1.25)
        soft = cv2.GaussianBlur(np.pad(cover, 12), (0, 0), 4)  # 닿은 그늘
        sx0, sy0, sx1, sy1 = max(0, x - 12), max(0, y - 10), min(picture.shape[1], x + w + 12), min(picture.shape[0], y + h + 14)
        shade = soft[sy0 - (y - 10) : sy1 - (y - 10), sx0 - (x - 12) : sx1 - (x - 12)]
        picture[sy0:sy1, sx0:sx1] *= 1 - 0.45 * shade[..., None]
        color = cv2.GaussianBlur(part, (0, 0), dice.uniform(0.3, 0.9)).astype(np.float32) * gain
        picture[y : y + h, x : x + w] = under * (1 - cover[..., None]) + color * cover[..., None]
        mask[y : y + h, x : x + w][solid] = number
        return scrap.kind, [x, y, x + w, y + h], axis, int(solid.sum())
