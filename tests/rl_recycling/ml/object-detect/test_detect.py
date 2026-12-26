"""python -m unittest test_detect   (이 폴더에서, libs/srf-gym/.venv)"""
import math
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import torch
from srf_gym.supervised import moving_average

torch.set_num_threads(2)

from data import CLASSES, image_axis
from detector_cfg import ObjectDetectCfg, load_cfg
from evaluate import average_precision, corners, fair, gripper_mask, score, score_items
from model import Net, loss
from train import Images

from detector import decode_centernet


def row(**over):
    base = dict(image="", size=(640, 360), cls=np.array([0, 6]), box=np.array([[100, 80, 220, 140], [300, 200, 420, 320]], np.float32), angle=np.array([0.3, math.nan], np.float32),
                distance=np.array([0.5, 1.5], np.float32), visible=np.array([1.0, 0.5], np.float32), truncated=np.array([False, False]), held=np.array([False, False]))
    return base | over


def answer(r, every=1.0):
    n = len(r["cls"])
    return dict(cls=r["cls"], score=np.full(n, 0.9) * every, box=r["box"], angle=np.nan_to_num(r["angle"]), confidence=np.where(np.isnan(r["angle"]), 0.0, 1.0))


class DetectTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.image = str(Path(self.folder.name) / "a.png")
        cv2.imwrite(self.image, np.zeros((360, 640, 3), np.uint8))

    def test_target_round_trip(self):
        """정답 → 망의 목표 → 서버의 풀기 = 처음 정답. 좌우로 뒤집어도 상자와 각이 같이 뒤집힌다."""
        for flip in (0.0, 1.0):
            r = row(image=self.image)
            _, heat, target = Images([r], ObjectDetectCfg(flip=flip), True)[0]
            got = decode_centernet(heat.numpy(), target[1:3].numpy(), target[3:5].numpy(), target[5:7].numpy(), 640, 360, 0.99, 20)
            order = np.argsort(got["cls"])
            box, angle = r["box"].copy(), 0.3
            if flip:
                box[:, [0, 2]], angle = 640 - box[:, [2, 0]], -0.3
            np.testing.assert_allclose(got["box"][order], box, atol=0.01)
            self.assertAlmostEqual(math.sin(2 * (got["angle"][order][0] - angle)), 0.0, places=4)
            np.testing.assert_allclose(got["confidence"][order], [1, 0], atol=1e-4)

    def test_tag_is_not_flipped(self):
        r = row(image=self.image, cls=np.array([0, CLASSES.index("tag/31")]))
        _, heat, _ = Images([r], ObjectDetectCfg(flip=1.0), True)[0]
        self.assertEqual(float(heat[0, 27, 40]), 1.0)  # 가운데 (160, 110) / 4

    def test_loss_learns_one_image(self):
        torch.manual_seed(0)
        cfg = ObjectDetectCfg(flip=0.0, width=160, height=96, channels=[8, 8, 16, 16, 16], deep=1)
        x, heat, target = (t[None] for t in Images([row(image=self.image)], cfg, True)[0])
        x = x.float() / 255 + torch.linspace(0, 1, 160)
        net = Net(len(CLASSES), cfg.channels, cfg.deep)
        optimizer = torch.optim.AdamW(net.parameters(), 3e-3)
        first = None
        for _ in range(30):
            total, _ = loss(net(x), heat, target, cfg)
            optimizer.zero_grad()
            total.backward()
            optimizer.step()
            first = first or total.item()
        self.assertLess(total.item(), first / 3)

    def test_moving_average_forgets_the_start(self):
        net = torch.nn.BatchNorm1d(2)
        ema = torch.optim.swa_utils.AveragedModel(net, multi_avg_fn=moving_average(0.999), use_buffers=True)
        ema.update_parameters(net)
        torch.nn.init.constant_(net.weight, 5.0)
        for _ in range(100):
            net.num_batches_tracked += 1
            ema.update_parameters(net)
        self.assertGreater(ema.module.weight.min().item(), 4.99)  # 늘 0.999 면 1.4
        self.assertEqual(ema.module.num_batches_tracked.item(), 100)

    def test_scorer(self):
        r = row()
        s = score([r], [answer(r)], [answer(r)])
        self.assertEqual((s["box"]["mAP50-95"], s["at_threshold"]["precision"], s["at_threshold"]["recall"]), (1.0, 1.0, 1.0))
        self.assertGreater(s["rotated"]["mAP50"], 0.99)
        y, x = np.argwhere(gripper_mask((640, 360)))[len(np.argwhere(gripper_mask((640, 360)))) // 2]
        wrong = dict(cls=np.array([3]), score=np.array([0.8]), box=np.array([[x - 4, y - 4, x + 4, y + 4]], np.float32), angle=np.zeros(1), confidence=np.zeros(1))
        s = score([r], [wrong], [wrong])
        self.assertEqual((s["at_threshold"]["false"], s["at_threshold"]["false_on_gripper"], s["at_threshold"]["recall"]), (1, 1, 0.0))
        self.assertAlmostEqual(average_precision(np.array([0.9, 0.8, 0.7]), np.array([1, 0, 1]), 2), (51 + 50 * 2 / 3) / 101)  # 손으로 센 것

    def test_real_photos_are_scored_by_kind(self):
        name = CLASSES.index
        found = dict(cls=np.array([name("can/crushed_coca_cola_250ml"), name("can/coca_cola_250ml"), name("tag/30"), name("bin/can"), name("bin/can"), name("pet/monster_ball_soda_220ml")]),
                     score=np.linspace(0.9, 0.4, 6), box=np.array([[10, 10, 50, 50], [11, 10, 50, 50], [90, 90, 99, 99], [0, 80, 90, 200], [100, 80, 200, 200], [300, 300, 340, 340]], np.float32))
        got = fair(row(ignore=np.array([[290, 290, 350, 350]], np.float32), ignore_bins=np.array([[0, 0, 95, 210]], np.float32)), found)
        self.assertEqual(got["cls"].tolist(), [name("can/coca_cola_250ml"), name("bin/can")])  # 캔 둘은 하나로 (ignore_bins 안이어도 남는다), 모르는 수거함 · 태그 · 애매한 자리는 빠진다
        self.assertIs(fair(row(), found), found)

    def test_items_are_three_kinds(self):
        """찌그러진 캔이라 답해도 캔이면 맞고, 박스는 정답에서도 답에서도 빠진다."""
        r, crushed = row(), CLASSES.index("can/crushed_coca_cola_250ml")
        said = answer(r) | {"cls": np.array([crushed, CLASSES.index("bin/can")])}
        s = score_items([r], [said], [said])
        self.assertEqual((s["truths"], list(s["classes"]), s["box"]["mAP50-95"], s["at_threshold"]["false"]), (1, ["can"], 1.0, 0))
        self.assertEqual(score([r], [said], [said])["at_threshold"]["recall"], 0.0)

    def test_axis_of_a_held_item_is_tilted(self):
        """아래를 보는 카메라: 바닥의 것은 yaw 로, 쥔 것은 자리와 3 차원 축으로."""
        camera = {"fx": 460.0, "fy": 460.0, "world_from_optical": {"t": [0, 0, 1.0], "r": [1, 0, 0, 0, -1, 0, 0, 0, -1]}}
        thing = {"lying": True, "variant": "can/coca_cola_250ml", "yaw": 0.5, "world": [0, 0, 0]}
        self.assertAlmostEqual(image_axis({"camera": camera}, thing), -0.5, places=5)
        held = thing | {"held": True, "center": [0.1, 0.0, 0.8], "axis": [0.0, math.cos(0.6), math.sin(0.6)]}  # 카메라 쪽으로 기울어 원근이 든다
        ends = [np.array([0.1 * 460 / (0.2 - s * 0.04 * math.sin(0.6)), -s * 0.04 * math.cos(0.6) * 460 / (0.2 - s * 0.04 * math.sin(0.6))]) for s in (-1, 1)]
        self.assertAlmostEqual(math.tan(image_axis({"camera": camera}, held)), (ends[1][1] - ends[0][1]) / (ends[1][0] - ends[0][0]), places=4)
        self.assertTrue(math.isnan(image_axis({"camera": camera}, held | {"axis": [0, 0, 1], "center": [0, 0, 0.8]})))

    def test_truth_is_cut_at_the_edge(self):
        cut = corners(np.array([[560, 100, 640, 200]], np.float32), [0.8], (640, 360))[0]
        whole = corners(np.array([[560, 100, 640, 200]], np.float32), [0.8])[0]
        self.assertGreater(whole[:, 0].max(), 645)
        self.assertLess(cv2.contourArea(cut), cv2.contourArea(whole))

    def test_cfg(self):
        self.assertEqual((load_cfg(["epochs=2", "lr=1"]).epochs, load_cfg(["lr=1"]).lr), (2, 1.0))
        for wrong in ("epoch=2", "epochs=2.5"):
            with self.assertRaises(SystemExit):
                load_cfg([wrong])
        with tempfile.TemporaryDirectory() as run:
            load_cfg(["epochs=7"]).save(Path(run))
            self.assertEqual(load_cfg(run=run).epochs, 7)


if __name__ == "__main__":
    unittest.main()
