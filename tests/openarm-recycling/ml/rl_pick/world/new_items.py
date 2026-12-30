"""new_items.py: 배울 때 한 번도 안 나온 물건들의 표 → out/new_items.txt (items.txt 와 같은 꼴). 채점에만 쓴다.

configs/objects/new 의 몸 (solid) 에서, 배우는 표에 같은 모양 · 세 변이 모두 NEAR 안으로 비슷한 것이 있으면 뺀다.
배우는 세상의 물건은 원기둥과 상자뿐이라 여기서 새로운 것은 크기의 비율과 무게다. 겉모양 (메시) 은 벨트 시뮬레이터에서도 이 몸으로 부딪친다.
  python -m rl_pick.world.new_items"""
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
NEAR = 0.05


def body(path):
    """모양 · 반폭 셋 (z 가 키) · 무게"""
    item = yaml.safe_load(path.read_text())
    solid = item["parts"]["solid"]
    if solid["shape"] == "cylinder":
        return "round", [solid["radius"], solid["radius"], solid["height"] / 2], item["mass"]
    return "box", [side / 2 for side in solid["size"]], item["mass"]


def main():
    seen = [line.split() for line in (HERE / "out/items.txt").read_text().splitlines()]
    order = lambda half: [*sorted(half[:2]), half[2]]
    known = {shape: np.array([order([float(v) for v in row[3:6]]) for row in seen if row[2] == shape]) for shape in ("round", "box")}
    rows = []
    for path in sorted((HERE / "../../../configs/objects/new").resolve().glob("*.yaml")):
        shape, half, mass = body(path)
        apart = np.abs(known[shape] / order(half) - 1).max(1).min()
        if apart > NEAR:
            rows.append(" ".join(map(str, (path.stem.removesuffix("_crushed"), path.stem, shape, *half, mass))))
        print(f"{path.stem:24} {shape:5} {apart:.2f} {'' if apart > NEAR else 'seen'}")
    (HERE / "out/new_items.txt").write_text("\n".join(rows) + "\n")
    print(len(rows), "items never seen")


if __name__ == "__main__":
    main()
