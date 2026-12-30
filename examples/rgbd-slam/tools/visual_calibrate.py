#!/usr/bin/env python3
"""녹화 하나로 폰의 시각 차이와 묶인 각도를 다듬는다: 카메라와 IMU 가 가장 덜 어긋나는 (rgbd_slam_visual_replay 의 residual 이 가장 작은) 값.
참값은 필요 없다. 시뮬 (2026-12-23): 시각 10 ms · 각도 0° 가 참인 걸음에서 residual 이 바로 거기서 가장 작았다.
  tools/visual_calibrate.py REPLAY F.mcap --rpy r,p,y --late S --xyz x,y,z [--gravity-removed] [--seconds 90]
맨 끝 줄: BEST late=… rpy=… residual=… (맨 처음 값의 residual 과 같이)
"""
import argparse
import concurrent.futures
import math
import os
import re
import subprocess
import tempfile


def main():
    p = argparse.ArgumentParser()
    p.add_argument("replay"), p.add_argument("bag")
    p.add_argument("--rpy", required=True), p.add_argument("--late", type=float, required=True), p.add_argument("--xyz", default="0,0,0")
    p.add_argument("--gravity-removed", action="store_true"), p.add_argument("--seconds", type=float, default=90.0), p.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) // 2))
    a = p.parse_args()
    state = [a.late, *map(float, a.rpy.split(","))]
    deg = math.pi / 180.0

    # 각도의 다듬기는 처음 자세에 작은 회전을 폰 좌표에서 곱한다 (rpy 를 바로 바꾸면 pitch 90° 가까이에서 두 축이 겹친다)
    def mat(r, q, y):
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(q), math.sin(q), math.cos(y), math.sin(y)
        return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]

    def rpy_of(turn):
        m, d = mat(*state[1:]), mat(*turn)
        r = [[sum(m[i][k] * d[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        return math.atan2(r[2][1], r[2][2]), math.asin(max(-1.0, min(1.0, -r[2][0]))), math.atan2(r[1][0], r[0][0])

    def cost(x):  # x = [late, 폰 좌표의 작은 회전 셋]
        with tempfile.TemporaryDirectory() as d:
            with open(d + "/p.yaml", "w") as f:
                f.write(f"imu_gravity_removed: {'true' if a.gravity_removed else 'false'}\nimu_time_offset: {x[0]:.6f}\n")
            out = subprocess.run([a.replay, "--bag", a.bag, "--odometry", "rgb-imu", "--out", d + "/o.csv", "--params-file", d + "/p.yaml", "--seconds", str(a.seconds),
                                  "--imu-rpy=" + ",".join(f"{v:.6f}" for v in rpy_of(x[1:])), "--imu-xyz=" + a.xyz], capture_output=True, text=True).stdout
        m = re.search(r"residual=([0-9.]+) ", out)
        value = float(m.group(1)) if m else 0.0
        return value if value > 0.0 else math.inf  # 크기를 못 찾았다

    x, step = [a.late, 0.0, 0.0, 0.0], [0.005, 1.5 * deg, 1.5 * deg, 1.5 * deg]
    with concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
        first = best = cost(x)
        for _ in range(3):  # 축마다 양쪽을 재고 포물선의 바닥으로. 한 바퀴마다 폭을 반으로
            tries = [[v + s * step[i] * (k == i) for k, v in enumerate(x)] for i in range(4) for s in (-1, 1)]
            costs = list(pool.map(cost, tries))
            move = list(x)
            for i in range(4):
                lo, hi = costs[2 * i], costs[2 * i + 1]
                if math.isinf(best):
                    move[i] += 0.0 if math.isinf(min(lo, hi)) else (step[i] if hi < lo else -step[i])
                    continue
                if math.isinf(lo) or math.isinf(hi):
                    continue
                bend = lo + hi - 2.0 * best
                move[i] += max(-step[i], min(step[i], 0.5 * step[i] * (lo - hi) / bend)) if bend > 0.0 else (step[i] if hi < lo else -step[i])
            options = [(best, x), *zip(costs, tries), (cost(move), move)]
            best, x = min(options, key=lambda o: o[0])
            step = [0.5 * s for s in step]
            print(f"  residual {best:.2f} · 시각 {1e3 * x[0]:.1f} ms · 각도 고침 {', '.join(f'{v / deg:.2f}' for v in x[1:])}°", flush=True)
    print(f"BEST late={x[0]:.5f} rpy={','.join(f'{v:.5f}' for v in rpy_of(x[1:]))} residual={best:.2f} first={first:.2f}")


if __name__ == "__main__":
    main()
