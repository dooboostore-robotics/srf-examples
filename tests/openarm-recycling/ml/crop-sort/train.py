"""오린 그림의 종류를 처음부터 배운다: train.py --run <폴더> data=<make_crops.py 의 train · val 이 있는 폴더> [name=value …]
마지막 에폭의 이동 평균을 <run>/models/<name>.onnx 로 낸다: val 은 시뮬 그림뿐이라 그것으로 고르면 진짜 사진을 덜 배운 에폭이 골라진다"""
import argparse
from pathlib import Path

import torch
from sorter_cfg import SorterCfg
from sorter_net import SorterNet
from sorter_trainer import SorterTrainer
from srf_gym.supervised import export_onnx, load_checkpoint


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("changes", nargs="*", metavar="name=value")
    parser.add_argument("--run", type=Path, required=True)
    args = parser.parse_args()
    cfg = SorterCfg.load(args.changes, args.run if (args.run / "checkpoints/last.pt").exists() else None)
    cfg.save(args.run)
    SorterTrainer(cfg, args.run).learn()
    net, out = SorterNet(len(cfg.classes), cfg.channels), args.run / "models" / f"{cfg.name}.onnx"
    load_checkpoint(net, args.run / "checkpoints/last.pt")
    out.parent.mkdir(exist_ok=True)
    export_onnx(net, torch.rand(1, 3, cfg.side, cfg.side), out, "image", ["scores"])
    print("[train] done:", out, flush=True)


if __name__ == "__main__":
    main()
