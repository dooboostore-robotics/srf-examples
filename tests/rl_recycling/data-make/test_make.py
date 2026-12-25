"""python -m unittest test_make   (이 폴더에서)"""
import io
import unittest
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from make import photo, seeds

CONFIG = yaml.safe_load((Path(__file__).parent / "config/data.yaml").read_text(encoding="utf-8"))


class MakeTest(unittest.TestCase):
    def test_seeds_do_not_overlap(self):
        seeds(CONFIG)
        with self.assertRaises(ValueError):
            seeds(CONFIG | {"seed": {"train": 21000, "val": 22000, "test": 32000}})  # train 1600 조각이 val 까지 간다
        v2 = yaml.safe_load((Path(__file__).parent / "config/data_v2.yaml").read_text(encoding="utf-8"))
        used = [set(span) for config in (CONFIG, v2) for span in seeds(config).values()]
        self.assertEqual(len(set.union(*used)), sum(map(len, used)))  # v2 를 배운 망을 v1 의 test 로 재도 본 장면이 없다

    def test_photo_keeps_size_and_place(self):
        rgb = np.zeros((360, 640, 3), np.uint8)
        rgb[100:140, 200:260] = 255
        for seed in range(20):
            data, quality = photo(rgb, CONFIG["photo"], np.random.default_rng(seed))
            self.assertTrue(CONFIG["photo"]["jpeg"][0] <= quality <= CONFIG["photo"]["jpeg"][1])
            gray = np.asarray(Image.open(io.BytesIO(data)).convert("L"), float)
            self.assertEqual(gray.shape, (360, 640))
            y, x = np.nonzero(gray > 128)  # 흐리고 잡음이 있어도 물체의 가운데는 그대로 (라벨이 맞게)
            self.assertLess(abs(x.mean() - 229.5) + abs(y.mean() - 119.5), 1.0)


if __name__ == "__main__":
    unittest.main()
