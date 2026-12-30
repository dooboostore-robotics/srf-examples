"""체크포인트 → 서버가 읽는 모델 폴더.  export.py runs/<시각> [best.pt]   → runs/<시각>/models/<이름>/{detector.onnx, classes.json}"""
import argparse
from pathlib import Path

from detector_cfg import load_cfg
from srf_gym.detect.export import export_detector


def export(run, checkpoint="best.pt"):
    """→ (모델 폴더, torch 와 onnx 출력의 가장 큰 차이)"""
    return export_detector(load_cfg(run=run), run, checkpoint, "우리 망 (CenterNet 식), {run} 의 {epoch} 에폭, val mAP50-95 {best:.3f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", nargs="?", default="best.pt")
    args = parser.parse_args()
    print("[export] %s (차이 %.0e)" % export(args.run, args.checkpoint))
