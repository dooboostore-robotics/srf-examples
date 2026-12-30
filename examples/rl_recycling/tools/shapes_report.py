#!/usr/bin/env python3
"""손이 물건 위로 내려가는 동안 object_detector/shapes 가 그 물건을 계속 내나 — rl_recycling_trial --watch 가 남긴 파일을 손 높이마다 센다.

  python3 tools/shapes_report.py watch.jsonl result.csv [낼 원자료.csv]

손 높이 = 손끝 높이 − 다 내려온 높이. 보고는 도착한 때가 아니라 stamp (카메라가 찍은 때) 로 칸에 넣는다. "전" = 내려가기 전 3 s.
보고/s = shapes 가 온 빠르기, 든 것 = 그 가운데 물건 (6 cm 안, 거르지 않은 것) 이 든 비율, 빈틈 = 물건이 든 보고 사이의 가장 긴 시간 (stamp).
오차 = 검출 − 진실 (몸 기준 x 앞 · y 왼쪽, z 는 물건 가운데, 축은 누운 것의 긴 축). 로봇 자세도 진실값.
"""
import bisect
import csv
import json
import math
import statistics
import sys

BINS = [("전", None, None), ("8~6", 0.06, 0.09), ("6~4", 0.04, 0.06), ("4~2", 0.02, 0.04), ("2~0.3", 0.003, 0.02), ("바닥", -0.01, 0.003)]
SIZES = {"can": (0.133, 0.0525), "pet": (0.170, 0.0528), "paper": (0.1145, 0.037)}  # 높이 · 누웠을 때 두께 (srf_simulator/objects)
BASE_LINK_Z = 0.010
NEAR = 0.06


def load(path):
    runs = []
    for line in open(path):
        if not line.endswith("}\n"):  # 아직 쓰는 중인 마지막 줄
            break
        row = json.loads(line)
        if "begin" in row:
            runs.append({"seed": row["begin"]["seed"], "tip": [], "robot": [], "truth": [], "shapes": [], "nudge": [], "descend": []})
        elif runs:
            kind = next(k for k in row if k != "t")
            if kind in runs[-1]:  # costmap 같은 줄은 여기서 안 쓴다
                runs[-1][kind].append((row["t"], row[kind]))
    return runs


def at(series, t):
    return series[max(0, bisect.bisect_right(series, t, key=lambda s: s[0]) - 1)][1]


def to_base(robot, x, y):
    dx, dy, c, s = x - robot["x"], y - robot["y"], math.cos(robot["yaw"]), math.sin(robot["yaw"])
    return c * dx + s * dy, -s * dx + c * dy


def found(report, x, y):
    kept = [s for s in report["shapes"] if s.get("rejected") is None]
    return min(kept, key=lambda s: math.hypot(s["base"][0] - x, s["base"][1] - y), default=None)


def truth_of(run, t, moved):
    if moved[0] < t < moved[0] + 0.5:  # 진실값은 0.5 s 마다 온다
        return moved[1]
    return at(run["truth"], t)["items"][0]


def descent(tip):
    """(시작, 끝, 바닥 높이): 8 cm 위에서 다 내려온 때까지"""
    low = min(p["z"] for _, p in tip)
    first = next(i for i, (_, p) in enumerate(tip) if p["z"] < low + 0.003)
    start = max((i for i in range(first) if tip[i][1]["z"] > low + 0.075), default=0)
    return tip[start][0], tip[first][0], low


def main():
    category = {int(r["seed"]): (r["category"], r["lying"] == "1") for r in csv.DictReader(open(sys.argv[2]))}
    rows, spent, spans = [], {}, {}
    for run in load(sys.argv[1]):
        if run["seed"] not in category or not all(run[k] for k in ("tip", "robot", "truth")):
            continue  # 아직 도는 중인 판
        kind, lying = category[run["seed"]]
        name = kind + (" 누움" if lying else " 섬")
        start, end, low = descent(run["tip"])

        def bin_of(t):
            if start - 3.0 <= t < start:
                return "전"
            height = at(run["tip"], t)["z"] - low
            return next((b for b, lo, hi in BINS if lo is not None and lo <= height < hi), None) if start <= t <= end + 0.6 else None

        for (a, _), (b, _) in zip(run["tip"], run["tip"][1:]):
            if where := bin_of(a):
                spent[name, where] = spent.get((name, where), 0.0) + b - a
        moved, seen = run["nudge"][0] if run["nudge"] else (math.inf, None), [start]
        for arrived, report in run["shapes"]:
            t = report["stamp"]
            where = bin_of(t)
            if where is None:
                continue
            item = truth_of(run, t, moved)
            yaw, robot = at(run["truth"], t)["items"][0]["yaw"], at(run["robot"], t)
            x, y = to_base(robot, item["x"], item["y"])
            shape = found(report, x, y)
            row = {"seed": run["seed"], "item": name, "bin": where, "stamp": t, "late": arrived - t, "height": at(run["tip"], t)["z"] - low, "moved": t > moved[0], "seen": 0}
            if shape and math.hypot(shape["base"][0] - x, shape["base"][1] - y) < NEAR:
                tall, thick = SIZES[kind]
                row |= {"seen": 1, "dx": shape["base"][0] - x, "dy": shape["base"][1] - y, "dz": shape["base"][2] + BASE_LINK_Z - (thick if lying else tall) / 2,
                        "axis": math.remainder(shape["axis"] - (yaw - robot["yaw"]), math.pi) if lying else None}
                if t >= start:
                    seen.append(t)
            rows.append(row)
        if moved[1]:  # 옮긴 뒤의 보고가 새 자리를 말하나, 옛 자리를 말하나
            old, robot = at(run["truth"], moved[0] - 0.01)["items"][0], at(run["robot"], moved[0])
            follow = []
            for _, report in run["shapes"]:
                if -1.0 < report["stamp"] - moved[0] < 8.0:
                    now = truth_of(run, report["stamp"], moved)  # 손가락이 다시 밀 수 있으니 부탁한 자리가 아니라 지금 진실값
                    a, b = to_base(robot, old["x"], old["y"]), to_base(robot, now["x"], now["y"])
                    shape, height = found(report, *b), (at(run["tip"], report["stamp"])["z"] - low) * 100
                    far = [math.hypot(shape["base"][0] - p[0], shape["base"][1] - p[1]) * 1000 for p in (a, b)] if shape else [999, 999]
                    follow.append("%+.1f s %.0f cm: %s" % (report["stamp"] - moved[0], height, "%.0f / %.0f" % tuple(far) if min(far) < NEAR * 1000 else "없음"))
            print("seed %d %s 옮긴 때부터 · 손 높이: 옛 자리 / 지금 자리까지 mm | %s" % (run["seed"], name, " | ".join(follow)))
        spans.setdefault(name, []).append(max(b - a for a, b in zip(seen, seen[1:] + [end])))

    print("%-11s %-6s %5s %6s %5s %6s %20s %20s %14s %16s %6s" % ("물건", "높이cm", "시간s", "보고/s", "보고", "든 것", "앞 mm 치우침±흩어짐", "옆 mm 치우침±흩어짐", "높이 mm", "축 ° (누움)", "늦음s"))
    for name in sorted(spans):
        for where, *_ in BINS:
            mine = [r for r in rows if r["item"] == name and r["bin"] == where]
            seen, time = [r for r in mine if r["seen"]], spent.get((name, where), 0.0)

            def text(key, scale):
                v = [r[key] * scale for r in seen if r[key] is not None]
                return "%+.1f ± %.1f" % (statistics.mean(v), statistics.pstdev(v)) if v else "-"
            print("%-11s %-6s %5.1f %6.1f %5d %5.0f%% %20s %20s %14s %16s %6.2f" % (
                name, where, time, len(mine) / time if time else 0, len(mine), 100 * len(seen) / len(mine) if mine else 0,
                text("dx", 1000), text("dy", 1000), text("dz", 1000), text("axis", 180 / math.pi), statistics.median([r["late"] for r in mine]) if mine else 0))
        print("%-11s 판 %d · 내리는 동안 물건을 못 본 가장 긴 시간 (판마다) %s s" % (name, len(spans[name]), " ".join("%.1f" % s for s in spans[name])))
    if len(sys.argv) > 3:
        with open(sys.argv[3], "w", newline="") as file:
            out = csv.DictWriter(file, ["seed", "item", "bin", "stamp", "late", "height", "moved", "seen", "dx", "dy", "dz", "axis"])
            out.writeheader()
            out.writerows(rows)
    if not any(r["seen"] for r in rows):
        sys.exit("물건이 든 보고가 하나도 없다: 검출이 아니라 듣는 쪽 (앱의 --relay) 부터 본다")


if __name__ == "__main__":
    main()
