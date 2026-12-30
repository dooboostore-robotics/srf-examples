"""시뮬레이터의 물건 목록에 받은 것을 더한다: make_items.py <configs/items.yaml> <낼 items.yaml> <물건 폴더 (make_photo_items.py 의 것)> [--share 0.4]
  data-make/config/data.yaml 의 items 나 벨트 시뮬레이터가 그대로 읽는다. 종류마다 share 만큼이 받은 물건이다. val · test_new 는 그대로: 견줄 수 있다"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402


def absolute(value, folder: Path):
    if isinstance(value, dict):
        return {k: absolute(v, folder) for k, v in value.items()}
    if isinstance(value, list):
        return [absolute(v, folder) for v in value]
    return str((folder / value).resolve()) if isinstance(value, str) and value.startswith(("./", "../")) else value


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("items", type=Path), parser.add_argument("out", type=Path), parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--share", type=float, default=0.4)
    args = parser.parse_args()
    if not 0 < args.share <= 1:
        parser.error("--share is above 0, up to 1")
    items = absolute(yaml.safe_load(args.items.read_text()), args.items.resolve().parent)
    for folder in args.folders:
        for name, one in yaml.safe_load((folder / "items.yaml").read_text()).items():
            items["kinds"][one["kind"]].setdefault("photos", []).append(str((folder / f"{name}.yaml").resolve()))
    for name, kind in items["kinds"].items():
        photos = kind.pop("photos", [])
        if not photos:
            continue
        kind["made"] = {k: round(v * (1 - args.share), 4) for k, v in kind["made"].items()}
        kind["measured"] = {"share": round(args.share / (1 - sum(kind["made"].values())), 4), "files": photos}  # share: made 가 아닌 것 가운데의 몫
        print(name, len(photos), "photo items ·", {k: v for k, v in kind["made"].items()})
    args.out.write_text("".join(f"{name}: {json.dumps(value, ensure_ascii=False)}\n" for name, value in items.items()))  # srf-engine 의 yaml 은 들여 쓰지 않은 목록을 읽지 않는다


if __name__ == "__main__":
    main()
