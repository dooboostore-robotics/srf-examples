#!/usr/bin/env python3
"""relax 도구의 출력 (장면 · seed 마다 한 파일) 을 모아 표로: relax.py FILE... [--all]
--all 이 없으면 가중치 0.2 · 1 · 2 를 look5 에서, 나머지는 하한 2 만 보인다."""
import collections
import sys

files = [a for a in sys.argv[1:] if a != "--all"]
rows = collections.defaultdict(lambda: [0] * 18)  # (숨김, 장면, 움직임, 하한, 규칙) -> 합
for name in files:
    for line in open(name, encoding="utf-8"):
        part = line.rstrip("\n").split("\t")
        if line.startswith("#") or len(part) != 23:
            continue
        scene, hidden, motion, weight, rule = part[:5]
        for where in {scene, "all" if scene == "empty" else "obstacles", "all"}:
            row = rows[hidden, where, motion, weight, rule]
            for i, v in enumerate(part[5:]):
                row[i] += int(v)


def pct(a, b):
    return f"{100 * a / b:5.1f}" if b else "    -"


print("움직임 하한 규칙    | 빈 장면 헛거절 % (물체 칸 탓) | 장애물 헛거절 % | 숨긴 장면: 허락  닿는 경로  놓침 (seen A B C) | 최악 받친 2/4/8 %      아무 데 2/4/8 %   | 잡음 %")
for motion in ("drive", "look1", "look3", "look5", "safe", "safeB"):
    for weight in ("0.2", "1.0", "2.0"):
        if weight != "2.0" and motion != "look5" and "--all" not in sys.argv:
            continue
        for rule in ("strict", "A", "B3", "B5", "C3", "C5", "A+B3", "A+B5", "A+C3", "A+C5", "A+B3+C5", "A+pad", "A+C3+pad"):
            e, o, h, a = (rows[k, s, motion, weight, rule] for k, s in (("0", "empty"), ("0", "obstacles"), ("1", "all"), ("0", "all")))
            if not a[0]:
                continue
            ok = a[0] - a[1]
            print(f"{motion:6} {weight} {rule:8}| {pct(e[1], e[0])} ({pct(e[2], e[0])}) n={e[0]:4} | {pct(o[1], o[0])} n={o[0]:4} | {h[3]:5} {h[4]:4} {h[5]:3} ({h[6]} {h[7]} {h[8]} {h[9]}) | "
                  + "/".join(pct(v, ok) for v in a[10:13]) + " " + "/".join(pct(v, ok) for v in a[13:16]) + f" n={ok:4} | {pct(a[17], a[16])}")
