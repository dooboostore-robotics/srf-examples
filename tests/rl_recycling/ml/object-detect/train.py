"""물체 검출기를 처음부터 배운다 (미리 배운 가중치 없음).
  train.py [이름=값 …]                      값은 detector_cfg.py
  train.py --run runs/<이름> [이름=값 …]      그 폴더에. 이미 있으면 마지막 에폭 다음부터
runs/<시각>/ 에 params/ · checkpoints/{last,best}.pt · log.jsonl · report.html · models/<이름>/ (detector.onnx + classes.json) 가 나온다."""
import argparse
import math
import random
from datetime import datetime
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from srf_gym.supervised import SupervisedTrainer

from data import CLASSES, load
from detector_cfg import HERE, load_cfg
from evaluate import score, score_items
from export import export
from model import STRIDE, Net, loss
from report import write_report

from detector import decode_centernet  # object-detector-server (evaluate 가 자리를 알려 준다)


def read(path, width, height):
    with Image.open(path) as image:
        image = image.convert("RGB")
        return np.asarray(image if image.size == (width, height) else image.resize((width, height), Image.BILINEAR))


class Images(torch.utils.data.Dataset):
    """→ 영상 (3, h, w) uint8 · 가운데의 봉우리 (클래스, h/4, w/4) · 칸마다의 정답 (8, h/4, w/4) = 가운데인가 · 크기 2 · 칸 안 2 · 축 2 · 무게"""

    def __init__(self, rows, cfg, train):
        self.rows, self.cfg, self.train = rows, cfg, train

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, i):
        cfg, row = self.cfg, self.rows[i]
        image, box, angle = read(row["image"], cfg.width, cfg.height), row["box"] / np.tile(row["size"], 2), row["angle"]
        if self.train and random.random() < cfg.flip and not any(CLASSES[c].startswith("tag/") for c in row["cls"]):
            image, box, angle = image[:, ::-1], np.stack([1 - box[:, 2], box[:, 1], 1 - box[:, 0], box[:, 3]], 1), math.pi - angle
        gw, gh = cfg.width // STRIDE, cfg.height // STRIDE
        heat, target = np.zeros((len(CLASSES), gh, gw), np.float32), np.zeros((8, gh, gw), np.float32)
        for i in np.argsort(-(box[:, 2:] - box[:, :2]).prod(1)):  # 큰 것부터: 겹친 칸은 작은 것의 몫
            c, (x0, y0, x1, y1), a = row["cls"][i], box[i], angle[i]
            cx, cy = (x0 + x1) / 2 * gw, (y0 + y1) / 2 * gh
            ix, iy = min(int(cx), gw - 1), min(int(cy), gh - 1)
            sx, sy = max(0.8, (x1 - x0) * gw / 6), max(0.8, (y1 - y0) * gh / 6)
            peak = np.exp(-((np.arange(gh) - iy) ** 2 / (2 * sy ** 2)))[:, None] * np.exp(-((np.arange(gw) - ix) ** 2 / (2 * sx ** 2)))
            heat[c] = np.maximum(heat[c], peak)
            axis = (0.0, 0.0) if math.isnan(a) else (math.cos(2 * a), math.sin(2 * a))
            near = peak > 0.6  # 가운데에서 폭 · 높이의 1/6 안
            target[1:, near] = np.array([x1 - x0, y1 - y0, 0, 0, *axis, 1 / near.sum()], np.float32)[:, None]
            target[[0, 3, 4], iy, ix] = 1.0, cx - ix, cy - iy
        return torch.from_numpy(image.transpose(2, 0, 1).copy()), torch.from_numpy(heat), torch.from_numpy(target)


def loader(rows, cfg, train):
    return torch.utils.data.DataLoader(Images(rows, cfg, train), cfg.batch, shuffle=train, drop_last=train, num_workers=cfg.workers, pin_memory=True)


@torch.no_grad()
def predict(net, rows, cfg):
    """→ 영상마다 (mAP 용, 서버가 내는 답). 서버와 같은 풀기. net 은 eval 로."""
    found, served = [], []
    for images, *_ in loader(rows, cfg, False):
        with torch.autocast(cfg.device, torch.float16, cfg.device == "cuda"):
            out = net(images.to(cfg.device).float() / 255)
        for one in zip(*(o.cpu().numpy() for o in out)):
            size = rows[len(found)]["size"]
            found.append(decode_centernet(*one, *size, 0.001, 100, every_class=True))
            served.append(decode_centernet(*one, *size, 0.4, 20))
    return found, served


class DetectorTrainer(SupervisedTrainer):
    def __init__(self, cfg, run):
        super().__init__(cfg, run)
        rows, self.val = load(Path(cfg.data) / "train", limit=cfg.limit), load(Path(cfg.data) / "val", limit=min(cfg.val, cfg.limit or cfg.val))
        self.full, self.empty = [r for r in rows if len(r["cls"])], [r for r in rows if not len(r["cls"])]
        self.per_epoch = len(self.full) + round(len(self.empty) * cfg.empty)
        self.steps = self.per_epoch // cfg.batch

    def make_net(self):
        return Net(len(CLASSES), self.cfg.channels, self.cfg.deep).to(memory_format=torch.channels_last)

    def batches(self, epoch):
        return loader(self.full + random.sample(self.empty, self.per_epoch - len(self.full)), self.cfg, True)

    def loss(self, net, batch):
        cfg, (images, heat, target) = self.cfg, batch
        x = images.to(cfg.device, non_blocking=True).float().div_(255)
        x = (x * (1 + cfg.jitter * (2 * torch.rand(len(x), 1, 1, 1, device=x.device) - 1)) * (1 + cfg.jitter / 2 * (2 * torch.rand(len(x), 3, 1, 1, device=x.device) - 1))).clamp_(0, 1)
        with self.autocast():
            out = net(x.to(memory_format=torch.channels_last))
        return loss(out, heat.to(cfg.device, non_blocking=True), target.to(cfg.device, non_blocking=True), cfg)

    def evaluate(self, net, epoch):
        found, self.served = predict(net, self.val, self.cfg)
        self.scores = s = score(self.val, found, self.served) | {"by_kind": score_items(self.val, found, self.served)}
        items, at = s["by_kind"], s["at_threshold"]
        values = {"items/mAP50-95": items["box"]["mAP50-95"], "items/mAP50": items["box"]["mAP50"], "items/precision": items["at_threshold"]["precision"], "items/recall": items["at_threshold"]["recall"],
                  "val/mAP50": s["box"]["mAP50"], "val/mAP50-95": s["box"]["mAP50-95"], "val/precision": at["precision"], "val/recall": at["recall"]}
        if s["angle"]["median"] is not None:  # 맞춘 누운 물품이 있을 때만
            values |= {"val/angle_median": s["angle"]["median"], "val/confident_lying": s["angle"]["confident_lying"]}
        return values["val/mAP50-95"], values, f"물품 셋 mAP50 {values['items/mAP50']:.3f} mAP50-95 {values['items/mAP50-95']:.3f} · 17 종류 {values['val/mAP50']:.3f} {values['val/mAP50-95']:.3f}"

    def saved(self, epoch):
        write_report(self.run, self.cfg, self.scores, self.val, self.served, epoch)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("changes", nargs="*", metavar="이름=값")
    parser.add_argument("--run", type=Path, metavar="runs/<이름>")
    args = parser.parse_args()
    run = args.run or HERE / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S")
    cfg = load_cfg(args.changes, run if (run / "checkpoints/last.pt").exists() else None)
    cfg.save(run)
    print(f"[train] {run}", flush=True)
    DetectorTrainer(cfg, run).learn()
    folder, difference = export(run)
    print(f"[train] 끝. {folder} (torch · onnx 차이 {difference:.0e})", flush=True)


if __name__ == "__main__":
    main()
