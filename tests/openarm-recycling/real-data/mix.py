"""여러 묶음을 하나의 학습 폴더로: mix.py <낼 폴더> <묶음 폴더>[:장수] ... --val <묶음 폴더>[:장수] ...    그림은 옮기지 않고 자리만 적는다 (labels.jsonl 의 절대 경로)"""
import argparse
import json
import random
from pathlib import Path


def lines(place, dice):
    folder, _, count = place.partition(":")
    folder = Path(folder).resolve()
    rows = [json.loads(line) for line in (folder / "labels.jsonl").read_text().splitlines()]
    for row in rows:
        row["image"] = str(folder / row["image"])
    if count and int(count) < len(rows):
        rows = dice.sample(rows, int(count))
    print(folder, len(rows), flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path), parser.add_argument("sets", nargs="+"), parser.add_argument("--val", nargs="+", required=True)
    args = parser.parse_args()
    dice = random.Random(1)
    for split, places in (("train", args.sets), ("val", args.val)):
        rows = [row for place in places for row in lines(place, dice)]
        dice.shuffle(rows)
        (args.out / split).mkdir(parents=True, exist_ok=True)
        (args.out / split / "labels.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))


if __name__ == "__main__":
    main()
