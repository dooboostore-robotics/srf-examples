from pathlib import Path

import torch
from belt_score import BeltScore
from detector import decode_centernet  # rl_recycling/object-detector-server (cfg 가 자리를 알려 준다)
from labels import load
from srf_gym.detect.trainer import DetectorTrainer
from srf_gym.supervised import averaged


class BeltTrainer(DetectorTrainer):
    def rows(self, split, limit):
        return load(Path(self.cfg.data) / split, self.cfg.classes, limit)

    def make_net(self):
        net = super().make_net()
        if self.cfg.start:
            net.start_from(averaged(torch.load(self.cfg.start, map_location="cpu", weights_only=True)))
        return net

    def decode(self, *answer, **options):
        return decode_centernet(*answer, **options)

    def evaluate(self, net, epoch):
        score = BeltScore(self.val, *self.predict(net, self.val), self.cfg.classes)
        ap, answers = score.ap(), score.at(0.4)
        at, angle = answers.at_threshold(), answers.angle(score.picked)
        values = {"val/mAP50": ap["picked"]["mAP50"], "val/mAP50-95": ap["picked"]["mAP50-95"], "val/precision": at["precision"], "val/recall": at["recall"]} | {f"val/AP50_{name}": v["AP50"] for name, v in ap["classes"].items()}
        if angle["median"] is not None:  # 맞춘 누운 것이 있을 때만
            values["val/angle_median"] = angle["median"]
        return values["val/mAP50-95"], values, "picked mAP50 {val/mAP50:.3f} mAP50-95 {val/mAP50-95:.3f} · precision {val/precision:.3f} recall {val/recall:.3f}".format(**values)
