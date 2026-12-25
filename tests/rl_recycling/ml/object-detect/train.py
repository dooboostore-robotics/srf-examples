"""물체 검출기를 처음부터 배운다 (미리 배운 가중치 없음).
  train.py [이름=값 …]                      값은 detector_cfg.py
  train.py --run runs/<이름> [이름=값 …]      그 폴더에. 이미 있으면 마지막 에폭 다음부터
runs/<시각>/ 에 params/ · checkpoints/{last,best}.pt · log.jsonl · report.html · models/<이름>/ (detector.onnx + classes.json) 가 나온다."""
import argparse
import json
import math
import os
import random
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from torch.optim.swa_utils import AveragedModel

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


def moving_average(decay):
    """처음엔 짧게, 갈수록 decay 까지 길게 평균한다: 늘 decay 면 몇천 걸음 동안 처음의 무작위 가중치가 남아 채점이 0 이 된다."""
    def update(mean, now, count):
        keep = min(decay, (1 + int(count)) / (10 + int(count)))
        if mean[0].is_floating_point():
            torch._foreach_lerp_(mean, now, 1 - keep)
        else:  # BatchNorm 이 센 걸음 수
            for a, b in zip(mean, now):
                a.copy_(b)
    return update


def loader(rows, cfg, train):
    return torch.utils.data.DataLoader(Images(rows, cfg, train), cfg.batch, shuffle=train, drop_last=train, num_workers=cfg.workers, pin_memory=True)


@torch.no_grad()
def predict(net, rows, cfg):
    """→ 영상마다 (mAP 용, 서버가 내는 답). 서버와 같은 풀기."""
    net.eval()
    found, served = [], []
    for images, *_ in loader(rows, cfg, False):
        with torch.autocast(cfg.device, torch.float16, cfg.device == "cuda"):
            out = net(images.to(cfg.device).float() / 255)
        for one in zip(*(o.cpu().numpy() for o in out)):
            size = rows[len(found)]["size"]
            found.append(decode_centernet(*one, *size, 0.001, 100, every_class=True))
            served.append(decode_centernet(*one, *size, 0.4, 20))
    return found, served


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("changes", nargs="*", metavar="이름=값")
    parser.add_argument("--run", type=Path, metavar="runs/<이름>")
    args = parser.parse_args()
    run = args.run or HERE / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S")
    last = run / "checkpoints/last.pt"
    cfg = load_cfg(args.changes, run if last.exists() else None)
    cfg.save(run)
    (run / "checkpoints").mkdir(exist_ok=True)
    print(f"[train] {run}", flush=True)

    torch.set_num_threads(4)
    random.seed(cfg.seed)
    torch.manual_seed(cfg.seed)
    torch.backends.cudnn.benchmark = True
    rows, val = load(Path(cfg.data) / "train", limit=cfg.limit), load(Path(cfg.data) / "val", limit=min(cfg.val, cfg.limit or cfg.val))
    full, empty = [r for r in rows if len(r["cls"])], [r for r in rows if not len(r["cls"])]
    per_epoch = len(full) + round(len(empty) * cfg.empty)
    steps = per_epoch // cfg.batch
    if not steps:
        raise SystemExit(f"한 묶음 ({cfg.batch}) 도 안 된다: 학습할 장 {per_epoch}")

    net = Net(len(CLASSES), cfg.channels, cfg.deep).to(cfg.device, memory_format=torch.channels_last)
    ema = AveragedModel(net, multi_avg_fn=moving_average(cfg.ema), use_buffers=True)
    optimizer = torch.optim.AdamW(net.parameters(), lr=cfg.lr, weight_decay=cfg.weight_decay)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, cfg.lr, total_steps=cfg.epochs * steps + 1, pct_start=0.1)
    scaler = torch.amp.GradScaler(cfg.device, enabled=cfg.device == "cuda")
    parts = {"net": net, "ema": ema, "optimizer": optimizer, "schedule": schedule, "scaler": scaler}
    done, best = 0, -1.0
    if last.exists():
        saved = torch.load(last, map_location=cfg.device, weights_only=True)
        for name, part in parts.items():
            part.load_state_dict(saved[name])
        done, best = saved["epoch"], saved["best"]
    log = open(run / "log.jsonl", "a", buffering=1, encoding="utf-8")

    def record(epoch, **values):
        for tag, value in values.items():
            log.write(json.dumps({"iteration": epoch, "tag": tag, "value": float(value)}) + "\n")

    for epoch in range(done + 1, cfg.epochs + 1):
        start, sums = time.monotonic(), {}
        random.seed(cfg.seed * 1000 + epoch)  # 이어 배워도 에폭마다 다른 배경
        net.train()
        for images, heat, target in loader(full + random.sample(empty, per_epoch - len(full)), cfg, True):
            x = images.to(cfg.device, non_blocking=True).float().div_(255)
            x = (x * (1 + cfg.jitter * (2 * torch.rand(len(x), 1, 1, 1, device=x.device) - 1)) * (1 + cfg.jitter / 2 * (2 * torch.rand(len(x), 3, 1, 1, device=x.device) - 1))).clamp_(0, 1)
            with torch.autocast(cfg.device, torch.float16, cfg.device == "cuda"):
                out = net(x.to(memory_format=torch.channels_last))
            total, terms = loss(out, heat.to(cfg.device, non_blocking=True), target.to(cfg.device, non_blocking=True), cfg)
            optimizer.zero_grad(set_to_none=True)
            scaler.scale(total).backward()
            scaler.unscale_(optimizer)
            torch.nn.utils.clip_grad_norm_(net.parameters(), 10.0)
            scaler.step(optimizer)
            scaler.update()
            schedule.step()
            ema.update_parameters(net)
            for name, term in {"total": total, **terms}.items():
                sums[name] = sums.get(name, 0.0) + term.detach()
        losses = {f"loss/{k}": v.item() / steps for k, v in sums.items()}
        if not math.isfinite(losses["loss/total"]):
            raise SystemExit(f"손실이 {losses['loss/total']}: 멈춘다 (마지막으로 좋은 것은 checkpoints/)")
        trained = time.monotonic() - start
        found, served = predict(ema.module, val, cfg)
        s = score(val, found, served) | {"by_kind": score_items(val, found, served)}
        ap, at, items = s["box"]["mAP50-95"], s["at_threshold"], s["by_kind"]
        record(epoch, **losses, **{"items/mAP50-95": items["box"]["mAP50-95"], "items/mAP50": items["box"]["mAP50"], "items/precision": items["at_threshold"]["precision"], "items/recall": items["at_threshold"]["recall"],
                                   "val/mAP50": s["box"]["mAP50"], "val/mAP50-95": ap, "val/precision": at["precision"], "val/recall": at["recall"],
                                   "time/minutes": (time.monotonic() - start) / 60, "time/images_per_s": steps * cfg.batch / trained})
        if s["angle"]["median"] is not None:  # 맞춘 누운 물품이 있을 때만
            record(epoch, **{"val/angle_median": s["angle"]["median"], "val/confident_lying": s["angle"]["confident_lying"]})
        better, best = ap > best, max(ap, best)
        state = {name: part.state_dict() for name, part in parts.items()} | {"epoch": epoch, "best": best}
        torch.save(state, last.with_suffix(".tmp"))
        os.replace(last.with_suffix(".tmp"), last)  # 저장하다 죽어도 앞의 것이 남는다
        if better:
            torch.save({"ema": state["ema"], "epoch": epoch, "best": best}, run / "checkpoints/best.pt")
        write_report(run, cfg, s, val, served, epoch)
        print(f"[{epoch}/{cfg.epochs}] 손실 {losses['loss/total']:.3f} · 물품 셋 mAP50 {items['box']['mAP50']:.3f} mAP50-95 {items['box']['mAP50-95']:.3f} · 17 종류 {s['box']['mAP50']:.3f} {ap:.3f} · {(time.monotonic() - start) / 60:.1f} 분 · GPU {torch.cuda.max_memory_allocated() / 1e9:.1f} GB", flush=True)
    folder, difference = export(run)
    print(f"[train] 끝. {folder} (torch · onnx 차이 {difference:.0e})", flush=True)


if __name__ == "__main__":
    main()
