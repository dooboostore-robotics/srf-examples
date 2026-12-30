#!/usr/bin/env python3
"""내리기 시작하는 순간 "미션이 본 자리 − 시뮬 참 자리" 를 팔 좌표로, 집기 성공 · 실패와 한 줄에. rl_recycling_trial --watch 가 남긴 파일에서.

  python3 tools/pick_report.py 낼.csv watch.jsonl...

본 자리 = 미션이 내리기로 부탁한 손끝 (x, y): 깊이 · 겉면 보정 · 페트 보정이 다 들어간 마지막 값 (rl_pick/descend). 참 자리 = 진실값의 물건 가운데.
팔 좌표: 원점 = joint1 축, 앞뒤 (radial) = 축에서 물건 쪽이 +, 좌우 (lateral) = 왼쪽이 +. 각도 (axis) = 누운 것의 긴 축, 검출 (shapes 마지막 보고) − 진실, ±90°.
다시 시도 (손목 각만 바꾼 같은 집기, 12 s 안) 는 첫 줄만 센다. held = 그 뒤 25 s 안에 손에 들려 3 s 넘게 있었다 (다시 시도까지), held_first = 다시 내려가기 전에 들렸다.
"""
import csv
import math
import statistics
import sys

from shapes_report import at, found, load, to_base

ARM_X = -0.08  # base_link 에서 joint1 축 (grasp.hpp kArmYawX)
FIELDS = ["file", "seed", "stamp", "item", "lying", "seen_x", "seen_y", "true_x", "true_y", "radial_mm", "lateral_mm", "axis_deg", "height_mm", "tip_radial_mm", "tip_lateral_mm", "held", "held_first"]


def picks(path):
    for run in load(path):
        last = -math.inf
        stamps = [goal["stamp"] for _, goal in run.get("descend", [])]
        for _, goal in run.get("descend", []):
            t = goal["stamp"]
            if t - last < 12.0:
                last = t
                continue
            last = t
            robot = at(run["robot"], t)
            items = [(i, *to_base(robot, i["x"], i["y"])) for i in at(run["truth"], t)["items"] if i["state"] not in ("bin", "held")]
            if not items:
                continue
            item, x, y = min(items, key=lambda i: math.hypot(i[1] - goal["x"], i[2] - goal["y"]))
            far = math.hypot(x - ARM_X, y)
            ux, uy = (x - ARM_X) / far, y / far
            dx, dy = goal["x"] - x, goal["y"] - y
            down = [(s, p) for s, p in run["tip"] if t < s < t + 14.0]
            low = min((p["z"] for _, p in down), default=0.0)
            tip = next((p for _, p in down if p["z"] < low + 0.003), None)  # 다 내려왔을 때 손끝이 정말 간 자리
            tx, ty = (tip["x"] - x, tip["y"] - y) if tip else (math.nan, math.nan)
            held = [s for s, truth in run["truth"] if t < s < t + 25.0 and any(i["id"] == item["id"] and i["state"] == "held" for i in truth["items"])]
            ok = bool(held) and held[-1] - held[0] > 3.0
            again = next((s for s in stamps if t < s < t + 12.0), math.inf)
            before = [r for _, r in run["shapes"] if t - 3.0 < r["stamp"] <= t]
            shape = found(before[-1], x, y) if before and item["lying"] else None
            yield {"file": path.split("/")[-1], "seed": run["seed"], "stamp": round(t, 2), "item": item["category"], "lying": int(item["lying"]),
                   "seen_x": round(goal["x"], 4), "seen_y": round(goal["y"], 4), "true_x": round(x, 4), "true_y": round(y, 4),
                   "radial_mm": round((dx * ux + dy * uy) * 1000, 1), "lateral_mm": round((-dx * uy + dy * ux) * 1000, 1),
                   "axis_deg": round(math.degrees(math.remainder(shape["axis"] - (item["yaw"] - robot["yaw"]), math.pi)), 1) if shape else "",
                   "height_mm": round(goal["z"] * 1000, 1), "tip_radial_mm": round((tx * ux + ty * uy) * 1000, 1), "tip_lateral_mm": round((-tx * uy + ty * ux) * 1000, 1), "held": int(ok), "held_first": int(ok and held[0] < again)}


def main():
    rows = [p for path in sys.argv[2:] for p in picks(path)]
    with open(sys.argv[1], "w", newline="") as file:
        out = csv.DictWriter(file, FIELDS)
        out.writeheader()
        out.writerows(rows)
    print("집기 %d 번, 첫 시도에 쥠 %d, 다시 시도까지 쥠 %d" % (len(rows), sum(r["held_first"] for r in rows), sum(r["held"] for r in rows)))
    print("%-10s %3s %3s | %s | %s | %s | %s | %s" % ("물건", "번", "성공", "본 자리 앞뒤 mm 평균±흩어짐 [끝]", "본 자리 좌우", "축 °", "손끝이 간 자리 앞뒤", "손끝 좌우"))
    for item in ("can", "pet", "paper"):
        for lying in (0, 1):
            mine = [r for r in rows if r["item"] == item and r["lying"] == lying]
            if not mine:
                continue

            def text(key):
                v = [r[key] for r in mine if r[key] != ""]
                return "%+.1f ± %.1f [%+.0f, %+.0f]" % (statistics.mean(v), statistics.pstdev(v), min(v), max(v)) if v else "-"
            print("%-10s %3d %3d | %s | %s | %s | %s | %s" % (item + (" 누움" if lying else " 섬"), len(mine), sum(r["held"] for r in mine),
                                                               *map(text, ("radial_mm", "lateral_mm", "axis_deg", "tip_radial_mm", "tip_lateral_mm"))))


if __name__ == "__main__":
    main()
