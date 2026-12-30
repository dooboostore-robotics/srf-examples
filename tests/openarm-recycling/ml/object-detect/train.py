"""벨트 위 분리수거 검출기를 처음부터 배운다 (미리 배운 가중치 없음). start=<best.pt> 면 우리가 배운 것에서 이어 배운다.
  train.py [name=value …]                      값은 cfg.py 와 srf_gym/detect/cfg.py
  train.py --run runs/<name> [name=value …]    그 폴더에. 이미 있으면 마지막 에폭 다음부터
runs/<시각>/ 에 params/ · checkpoints/{last,best}.pt · log.jsonl · models/<이름>/ (detector.onnx + classes.json) 가 나온다."""
import argparse
from datetime import datetime
from pathlib import Path

from cfg import HERE, BeltDetectorCfg
from belt_trainer import BeltTrainer
from srf_gym.detect.export import export_detector


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("changes", nargs="*", metavar="name=value")
    parser.add_argument("--run", type=Path, metavar="runs/<name>")
    args = parser.parse_args()
    run = args.run or HERE / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S")
    cfg = BeltDetectorCfg.load(args.changes, run if (run / "checkpoints/last.pt").exists() else None)
    cfg.save(run)
    BeltTrainer(cfg, run).learn()
    folder, difference = export_detector(cfg, run)
    print(f"[train] done: {folder} (network and onnx differ by {difference:.0e})", flush=True)


if __name__ == "__main__":
    main()
