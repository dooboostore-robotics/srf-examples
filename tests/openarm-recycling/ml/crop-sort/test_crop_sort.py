"""python3 test_crop_sort.py"""
import unittest

import sorter_cfg  # noqa: F401  (srf_gym 의 자리)
import numpy as np
from crop import crop
from two_stage import TwoStage


class Finds:
    def detect(self, image, threshold, top):
        return {"box": np.array([[0, 0, 20, 10], [30, 30, 50, 40]]), "cls": np.array([5, 5]), "score": np.array([0.9, 0.5])}


class Sorts:
    def run(self, names, given):
        return [np.eye(8)[[int(given["image"].mean() > 0.5)]]]


class CropSortTest(unittest.TestCase):
    def test_the_box_lies_in_the_middle(self):
        picture = np.zeros((100, 200, 3), np.uint8)
        picture[40:60, 100:140] = 255
        got = crop(picture, [100, 40, 140, 60], 80, 2.0)[..., 0] > 128
        rows, columns = np.flatnonzero(got.any(1)), np.flatnonzero(got.any(0))
        self.assertTrue(abs(rows.mean() - 39.5) <= 1 and abs(columns.mean() - 39.5) <= 1 and abs(len(columns) - 40) <= 2 and abs(len(rows) - 20) <= 2)

    def test_only_the_kind_changes(self):
        picture = np.zeros((60, 60, 3), np.uint8)
        picture[25:, 25:] = 255
        found = TwoStage(Finds(), Sorts(), sorter_cfg.SorterCfg()).detect(picture)
        self.assertEqual((found["cls"].tolist(), found["score"].tolist()), ([0, 1], [0.9, 0.5]))


if __name__ == "__main__":
    unittest.main()
