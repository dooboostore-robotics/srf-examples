"""물체 검출기를 처음부터 배운다 (미리 배운 가중치 없음).
  train.py [이름=값 …]                      값은 detector_cfg.py
  train.py --run runs/<이름> [이름=값 …]      그 폴더에. 이미 있으면 마지막 에폭 다음부터
runs/<시각>/ 에 params/ · checkpoints/{last,best}.pt · log.jsonl · report.html · models/<이름>/ (detector.onnx + classes.json) 가 나온다."""
import argparse
from datetime import datetime
from pathlib import Path

from data import load
from detector_cfg import HERE, load_cfg
from evaluate import score, score_items
from export import export
from report import write_report
from srf_gym.detect.pictures import Pictures as Images  # noqa: F401 (test_detect)
from srf_gym.detect.trainer import DetectorTrainer

from detector import decode_centernet  # object-detector-server (evaluate 가 자리를 알려 준다)


class RecyclingTrainer(DetectorTrainer):
    def rows(self, split, limit):
        return load(Path(self.cfg.data) / split, limit=limit)

    def decode(self, *answer, **options):
        return decode_centernet(*answer, **options)

    def evaluate(self, net, epoch):
        found, self.served = self.predict(net, self.val)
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
    RecyclingTrainer(cfg, run).learn()
    folder, difference = export(run)
    print(f"[train] 끝. {folder} (torch · onnx 차이 {difference:.0e})", flush=True)


if __name__ == "__main__":
    main()
