"""체크포인트 → 서버가 읽는 모델 폴더.  export.py runs/<시각> [best.pt]   → runs/<시각>/models/<이름>/{detector.onnx, classes.json}"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from data import CLASSES
from detector_cfg import load_cfg
from model import Net


def export(run, checkpoint="best.pt"):
    """→ (모델 폴더, torch 와 onnx 출력의 가장 큰 차이)"""
    import onnxruntime as ort
    cfg = load_cfg(run=run)
    net = Net(len(CLASSES), cfg.channels, cfg.deep)
    saved = torch.load(Path(run) / "checkpoints" / checkpoint, map_location="cpu", weights_only=True)
    net.load_state_dict({k.removeprefix("module."): v for k, v in saved["ema"].items() if k.startswith("module.")})
    net.eval()
    folder = Path(run) / "models" / cfg.name
    folder.mkdir(parents=True, exist_ok=True)
    x = torch.rand(1, 3, cfg.height, cfg.width)
    torch.onnx.export(net, x, folder / "detector.onnx", input_names=["image"], output_names=["heat", "size", "offset", "angle"], opset_version=17, dynamo=False)
    (folder / "classes.json").write_text(json.dumps({"classes": CLASSES, "width": cfg.width, "height": cfg.height, "format": "centernet", "description": f"우리 망 (CenterNet 식), {Path(run).resolve().name} 의 {saved['epoch']} 에폭, val mAP50-95 {saved['best']:.3f}"}, ensure_ascii=False), encoding="utf-8")
    session = ort.InferenceSession(str(folder / "detector.onnx"), providers=["CPUExecutionProvider"])
    with torch.no_grad():
        difference = max(float(np.abs(a.numpy() - b).max()) for a, b in zip(net(x), session.run(None, {"image": x.numpy()})))
    if difference > 1e-3:
        raise RuntimeError(f"onnx 가 torch 와 다르다: {difference}")
    return folder, difference


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", nargs="?", default="best.pt")
    args = parser.parse_args()
    print("[export] %s (차이 %.0e)" % export(args.run, args.checkpoint))
