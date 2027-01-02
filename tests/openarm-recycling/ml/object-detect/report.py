"""학습이 끝난 run 의 보고서 한 장: 채점 (evaluate.py 의 scores.json) · 학습 곡선 · 틀린 것. 밖에서 받는 것이 없는 HTML 이다.
  report.py <run 폴더> [--beside <다른 run 폴더>]    → <run 폴더>/report.html. 둘은 같은 묶음으로 채점한 것이어야 한다"""
import argparse
import json
from pathlib import Path

import cv2

from cfg import BeltDetectorCfg
from belt_score import PICKED
from srf_gym.report import Report, jpeg, section, write_page

CURVES = {"val/mAP50-95": "집는 것 mAP50-95", "val/mAP50": "집는 것 mAP50", "val/precision": "정밀도 (문턱 0.4)", "val/recall": "재현율 (문턱 0.4)", "val/angle_median": "긴 축 오차 가운데 (도)", "loss/total": "손실"}
SETS = {"test_new": "처음 보는 물건", "test_v2": "지어낸 물건의 새 장면", "test_v1": "v1 물건의 새 장면", "test": "새 장면", "real": "진짜 사진 (다른 로봇의 손목)"}
PLACES = {"chest": "가슴", "wrists": "손목", "chest, stand 0.42-0.55 m": "가슴, 받침 0.42 – 0.55 m", "chest, stand 0.55-0.69 m": "가슴, 받침 0.55 – 0.69 m", "chest, stand 0.69-0.82 m": "가슴, 받침 0.69 – 0.82 m"}


class ScoredRun:
    """배운 폴더 하나와 그 채점"""

    def __init__(self, folder):
        self.folder, self.cfg = folder, BeltDetectorCfg.load([], folder)
        self.model = folder / "models" / self.cfg.name
        self.scores = json.loads((self.model / "scores.json").read_text(encoding="utf-8"))


class BeltReport:
    def __init__(self, run, beside=None):
        self.run, self.runs = run, [run] + ([beside] if beside else [])
        if beside and (beside.scores.keys() != run.scores.keys() or beside.cfg.classes != run.cfg.classes):
            raise SystemExit("the two runs were not scored on the same sets and classes")

    def rows(self, head, lines):
        """lines: [(이름, 점수 → 칸들)]. 이름마다 run 하나에 한 줄"""
        return [["", "망", *head], *[[name, run.cfg.name, *line(run.scores)] for name, line in lines for run in self.runs]]

    def parts(self, places):
        """places: [(이름, 묶음, 그 안의 부분)]"""
        kinds = self.run.cfg.classes

        def line(split, part):
            def cells(scores):
                s = scores[split][part]
                return [s["images"], s["scenes"], s["picked"]["mAP50"], s["picked"]["mAP50-95"], *[f"{s['each'][k]['precision']:.0%} · {s['each'][k]['recall'] or 0:.0%}" for k in kinds]]
            return cells
        return self.rows(["장수", "장면", "mAP50", "mAP50-95", *[f"{k} 정밀도 · 재현율" for k in kinds]], [(name, line(split, part)) for name, split, part in places])

    def kinds(self):
        """처음 보는 물건: 종류마다 한 줄"""
        def line(kind):
            def cells(scores):
                parts = scores["test_new"]
                each, said = parts["all"]["each"][kind], parts["taken_for"][kind]
                return [sum(said.values()), *[parts[place]["classes"].get(kind, {}).get("AP50", "–") for place in ("all", "chest", "wrists")], f"{each['precision']:.0%}", f"{each['recall'] or 0:.0%}"]
            return cells
        return self.rows(["정답", "AP50", "가슴 AP50", "손목 AP50", "정밀도", "재현율"], [(kind, line(kind)) for kind in self.run.cfg.classes])

    def taken_for(self):
        """처음 보는 물건: 가로 = 무엇이라 했나, 세로 = 정답. 물건의 수"""
        said = self.run.scores["test_new"]["taken_for"]
        return [["정답", *[f"{k} 라 함" for k in self.run.cfg.classes], "못 찾음"], *[[kind, *said[kind].values()] for kind in self.run.cfg.classes]]

    @staticmethod
    def picture(path):
        image = cv2.imread(str(path))
        image = cv2.resize(image, None, fx=min(1, 1600 / image.shape[1]), fy=min(1, 1600 / image.shape[1]), interpolation=cv2.INTER_AREA)
        return jpeg(cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes())

    def write(self):
        run, series = self.run, Report(self.run.folder).series()
        new = [one.scores["test_new"]["all"]["each"] for one in self.runs]
        tiles = [(f"{new[0][k][what]:.0%}", f"처음 보는 {k} {name}" + (f" ({self.runs[1].cfg.name} {new[1][k][what]:.0%})" if len(new) > 1 else "")) for k in PICKED for what, name in (("recall", "재현율"), ("precision", "정밀도"))]
        return write_page(run.folder / "report.html", f"{run.cfg.name}: 벨트 위 분리수거 검출기", tiles, [
            section("묶음마다", "재현율 = 있는 것 가운데 찾은 몫, 정밀도 = 찾았다고 한 것 가운데 맞은 몫. 문턱 0.4 · IoU 0.5 · 종류까지 맞아야. mAP 는 집는 것 (통이 있는 종류) 의 평균. 진짜 사진 말고는 모두 시뮬레이터 그림이다",
                    self.parts([(SETS.get(split, split), split, "all") for split in run.scores])),
            section("처음 보는 물건, 카메라마다", rows=self.parts([(PLACES[name], "test_new", name) for name in run.scores["test_new"] if name in PLACES])),
            section("처음 보는 물건, 종류마다", rows=self.kinds()),
            section("무엇을 무엇이라 했나 (처음 보는 물건, 문턱 0.4)", rows=self.taken_for()),
            section("문턱을 바꾸면 (처음 보는 물건)", rows=[["문턱", "정밀도", "재현율", "헛것"], *[[t, v["precision"], v["recall"], v["false"]] for t, v in run.scores["test_new"]["thresholds"].items()]]),
            section("학습 곡선", "가로는 에폭, 채점은 val 로", curves=[(name, series[tag]) for tag, name in CURVES.items() if tag in series]),
            *[section(f"가장 나쁘게 틀린 것: {SETS.get(split, split)}", pictures=[("빨강 = 놓친 것 · 자주 = 헛것 · 녹색 = 정답", self.picture(run.model / f"misses_{split}.jpg"))]) for split in run.scores],
        ])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--beside", type=Path)
    args = parser.parse_args()
    print(BeltReport(ScoredRun(args.run), ScoredRun(args.beside) if args.beside else None).write())


if __name__ == "__main__":
    main()
