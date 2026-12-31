"""python3 test_teacher.py"""
import unittest

from agree import agree
from fill import fill
from trust import choose

C = ["metal", "paper", "carton", "plastic", "film", "glass", "styrofoam", "other"]


def thing(kind, box, ratio=1.0):
    return {"variant": kind, "bbox": box, "visible_ratio": ratio}


def score(kind, p):
    return [p if c == kind else 0.01 for c in C]


class TeacherTest(unittest.TestCase):
    def test_only_what_is_missing_and_trusted_is_filled(self):
        objects = [thing("film", [0, 0, 100, 100]), thing("other", [300, 100, 340, 140], 0.0), thing("other", [500, 300, 540, 340], 0.0)]
        boxes = [[10, 10, 90, 90], [290, 90, 390, 190], [300, 100, 380, 180], [400, 10, 460, 60], [400, 200, 460, 260]]
        scores = [score("plastic", 0.99), score("plastic", 0.9), score("metal", 0.85), score("plastic", 0.4), score("paper", 0.95)]
        out, kinds = fill(objects, boxes, scores, C, {"plastic": 0.6, "metal": 0.6}, 640, 360)
        self.assertEqual(kinds, ["plastic"])  # 사람의 것과 겹침 · 앞의 것과 겹침 · 낮은 점수 · 믿지 않는 종류는 빠진다
        self.assertEqual([o["bbox"] for o in out], [[0, 0, 100, 100], [290, 90, 390, 190], [500, 300, 540, 340]])  # 채운 상자 안의 "모른다" 칸도 빠진다

    def test_where_the_teacher_differs_the_human_answer_stands_alone(self):
        objects = [thing("film", [0, 0, 100, 100]), thing("film", [200, 0, 300, 100]), thing("film", [400, 0, 500, 100])]
        count = agree(objects, [[2, 2, 98, 98], [200, 0, 300, 100], [430, 60, 600, 200]], [score("film", 0.7), score("plastic", 0.7), score("film", 0.9)], C)
        self.assertEqual(dict(count), {"agreed": 1, "against": 1, "unseen": 1})
        self.assertEqual([o.get("teacher") for o in objects], [score("film", 0.7), None, None])

    def test_a_threshold_needs_enough_and_good_ones_above(self):
        self.assertEqual(choose({0.2: 50, 0.5: 95, 0.8: 10}, {0.2: 100, 0.5: 100, 0.8: 10}), 0.5)
        self.assertIsNone(choose({0.5: 10}, {0.5: 10}))
        self.assertIsNone(choose({0.2: 99, 0.5: 50}, {0.2: 100, 0.5: 60}))


if __name__ == "__main__":
    unittest.main()
