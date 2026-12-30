"""ml/rl_pick 의 상한 재기가 읽는 꼴로 (rl_pick/scan.py 의 ScanSet): make_grip_sets.py <물건 폴더> <낼 폴더> [--each 100]    종류를 고르게 섞어 <낼 폴더>/<차례>/ 로 나눈다"""
import argparse
import random
import shutil
from pathlib import Path

import yaml

THIN = 0.006  # m: 상한 재기는 이보다 얇은 것을 놓지 않는다


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("items", type=Path), parser.add_argument("out", type=Path), parser.add_argument("--each", type=int, default=100)
    args = parser.parse_args()
    listed = yaml.safe_load((args.items / "items.yaml").read_text())
    things = {one["thing"]: name for name, one in sorted(listed.items()) if min(one["size"]) >= THIN}  # 물건마다 하나
    names = sorted(things.values())
    random.Random(1).shuffle(names)
    shutil.rmtree(args.out, ignore_errors=True)
    for k in range(0, len(names), args.each):
        folder, items = args.out / str(k // args.each), {}
        for i, name in enumerate(names[k : k + args.each]):
            (folder / name).mkdir(parents=True)
            shutil.copy(args.items / name / "piece.obj", folder / name / "piece_0.obj")
            items[name] = {"split": "new" if i % 4 == 0 else "train", "kind": listed[name]["kind"], "size": listed[name]["size"], "mass": yaml.safe_load((args.items / f"{name}.yaml").read_text())["mass"], "pieces": 1}
        (folder / "items.yaml").write_text(yaml.safe_dump(items, sort_keys=False))
    print(len(names), "items in", len(list(args.out.iterdir())), "sets", flush=True)


if __name__ == "__main__":
    main()
