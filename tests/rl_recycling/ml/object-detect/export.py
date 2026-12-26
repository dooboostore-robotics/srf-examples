"""체크포인트 → 서버가 읽는 모델 폴더.  export.py runs/<시각> [best.pt]   → runs/<시각>/models/<이름>/{detector.onnx, classes.json}"""
import argparse
import json
from pathlib import Path

import torch
from srf_gym.supervised import export_onnx, load_checkpoint

from data import CLASSES
from detector_cfg import load_cfg
from model import Net


def export(run, checkpoint="best.pt"):
    """→ (모델 폴더, torch 와 onnx 출력의 가장 큰 차이)"""
    cfg = load_cfg(run=run)
    net = Net(len(CLASSES), cfg.channels, cfg.deep)
    saved = load_checkpoint(net, Path(run) / "checkpoints" / checkpoint)
    folder = Path(run) / "models" / cfg.name
    folder.mkdir(parents=True, exist_ok=True)
    difference = export_onnx(net, torch.rand(1, 3, cfg.height, cfg.width), folder / "detector.onnx", "image", ["heat", "size", "offset", "angle"])
    (folder / "classes.json").write_text(json.dumps({"classes": CLASSES, "width": cfg.width, "height": cfg.height, "format": "centernet", "description": f"우리 망 (CenterNet 식), {Path(run).resolve().name} 의 {saved['epoch']} 에폭, val mAP50-95 {saved['best']:.3f}"}, ensure_ascii=False), encoding="utf-8")
    return folder, difference


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", nargs="?", default="best.pt")
    args = parser.parse_args()
    print("[export] %s (차이 %.0e)" % export(args.run, args.checkpoint))
