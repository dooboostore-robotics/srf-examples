"""선생을 어디까지 믿나: trust.py <labels 폴더> <see.py 의 파일> <낼 파일.json>
사람의 정답과 겹친 (IoU 0.5) 상자에서 종류가 맞은 몫을 묶음 · 종류 · 점수마다. 몫이 PRECISION 을 넘는 가장 낮은 문턱을 고르고, 볼 것이 LEAST 개가 안 되면 믿지 않는다.
겹치지 않은 상자는 헛것인지 정답이 빠진 것인지 여기서는 모른다: 수만 적는다"""
import json
import sys
from collections import Counter
from pathlib import Path

import teacher  # noqa: F401  (자리)
from cfg import BeltDetectorCfg
from detector import box_iou
import numpy as np

PRECISION, LEAST, STEPS = 0.9, 30, [t / 100 for t in range(20, 95, 5)]


def choose(right, count):
    """문턱마다의 (맞은 수, 센 수) → 가장 낮은 믿을 문턱, 없으면 None. 그 위의 문턱도 모두 믿을 만해야 한다 (볼 것이 있는 데까지)"""
    good = None
    for t in sorted(count, reverse=True):
        if count[t] < LEAST:
            continue
        if right[t] / count[t] < PRECISION:
            break
        good = t
    return good


def main():
    folder, seen, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    classes, right, count, alone, chosen = BeltDetectorCfg().classes, Counter(), Counter(), Counter(), {}
    for line, saw in zip((folder / "labels.jsonl").read_text().splitlines(), seen.read_text().splitlines()):
        row, saw = json.loads(line), json.loads(saw)
        assert row["image"] == saw["image"]
        truths = [o for o in row["objects"] if o["visible_ratio"] >= 0.3]
        if not saw["box"]:
            continue
        over = box_iou(np.array(saw["box"]), np.array([o["bbox"] for o in truths]).reshape(-1, 4)) if truths else np.zeros((len(saw["box"]), 0))
        for p, near in zip(saw["p"], over):
            kind, source = classes[int(np.argmax(p))], row["camera"]["name"]
            for t in STEPS:
                if max(p) >= t:
                    if len(near) and near.max() >= 0.5:
                        count[source, kind, t] += 1
                        right[source, kind, t] += truths[int(near.argmax())]["variant"] == kind
                    else:
                        alone[source, kind, t] += 1
    for source in sorted({k[0] for k in count | alone}):
        for kind in classes:
            t = choose({t: right[source, kind, t] for t in STEPS}, {t: count[source, kind, t] for t in STEPS})
            if t:
                chosen.setdefault(source, {})[kind] = t
            print(f"{source:9s} {kind:9s} from {t} | " + " ".join(f"{s:.2f}: {right[source, kind, s]}/{count[source, kind, s]} +{alone[source, kind, s]}" for s in STEPS[::2]), flush=True)
    out.write_text(json.dumps(chosen, indent=1))


if __name__ == "__main__":
    main()
