#!/usr/bin/env python3
"""rgbd_slam_visual_replay 가 적은 자세를 참값 (또는 견줄 자세) 과 견준다. numpy 만 쓴다.
  tools/visual_score.py EST.csv REF.csv [--label NAME] [--start S] [--windows]
REF 는 sim/truth (t,x,y,z,roll,pitch,yaw) 나 같은 도구의 icp 자세 (t,x,y,z,qx,…). 실물에는 참값이 없다: icp 와 견준 숫자는 오차가 아니라 둘의 차이다.
  sim3  크기까지 맞춘 ATE rmse (m) — 영상만일 때 봐야 할 값. 크기의 흐름은 이 값에 숨는다 → drift 를 같이 본다
  se3   크기를 안 맞춘 (yaw + 이동만) ATE rmse (m) — 미터라고 말하는 추정만
  scale 추정 1 이 참값 몇 m 인가 (rgb-imu 는 1 이어야 한다) · drift 5 초 창마다 구한 크기의 최대 / 최소 (1 m 넘게 움직인 창만)
  gap   첫 자세 뒤에 자세가 없던 시간의 비율 · begin 첫 자세까지 (s) · yaw 맞춘 뒤 rmse / 끝 (°)
"""
import argparse
import numpy as np


def load(path):
    with open(path) as f:
        names = f.readline().strip().split(",")
        if not f.readline():
            return None
    d = np.atleast_2d(np.loadtxt(path, delimiter=",", skiprows=1))
    if d.size == 0:
        return None
    c = {n: d[:, i] for i, n in enumerate(names)}
    if "metric" in c and c["metric"].any():  # 미터라고 말하는 추정은 미터인 자세만 채점한다: 나머지는 빈 시간이다
        c = {n: v[c["metric"] > 0] for n, v in c.items()}
    if "qw" in c:
        x, y, z, w = c["qx"], c["qy"], c["qz"], c["qw"]
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    else:
        yaw = c["yaw"]
    return c["t"], np.stack([c["x"], c["y"], c["z"]], 1), np.unwrap(yaw)


def align(a, b, scale, planar):
    """b ≈ s R a + t"""
    ma, mb = a.mean(0), b.mean(0)
    x, y = a - ma, b - mb
    if planar:  # yaw 와 이동만
        yaw = np.arctan2((x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]).sum(), (x[:, 0] * y[:, 0] + x[:, 1] * y[:, 1]).sum())
        r = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    else:
        u, _, vt = np.linalg.svd(y.T @ x)
        r = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    s = ((y * (x @ r.T)).sum() / (x * x).sum()) if scale else 1.0
    return s, r, mb - s * r @ ma


def main():
    p = argparse.ArgumentParser()
    p.add_argument("estimate"), p.add_argument("reference"), p.add_argument("--label", default="")
    p.add_argument("--start", type=float, default=0.0), p.add_argument("--windows", action="store_true")
    a = p.parse_args()
    ref = load(a.reference)
    try:
        est = load(a.estimate)
    except (ValueError, IndexError):
        est = None
    if est is None or len(est[0]) < 20:
        print(f"SCORE {a.label} 자세가 없다")
        return
    te, pe, ye = est
    tr, pr, yr = ref
    use = (tr >= max(te[0], tr[0] + a.start)) & (tr <= te[-1])
    near = np.searchsorted(te, tr).clip(1, len(te) - 1)
    hole = te[near] - te[near - 1] > 0.2  # 자세가 빈 사이는 이어 만들지 않는다
    # 견줄 자세의 시각마다: 앞뒤 추정을 곧게 잇는다
    idx = np.where(use & ~hole)[0]
    q = np.stack([np.interp(tr[idx], te, pe[:, k]) for k in range(3)], 1)
    yaw = np.interp(tr[idx], te, ye)
    b, t = pr[idx], tr[idx]
    s, r, m = align(q, b, True, False)
    e3 = np.linalg.norm(s * q @ r.T + m - b, axis=1)
    _, rp, mp = align(q, b, False, True)
    e = np.linalg.norm(q @ rp.T + mp - b, axis=1)
    dy = yaw - yr[idx]
    dy = np.degrees(np.unwrap(dy - np.median(dy)))
    length = np.linalg.norm(np.diff(b, axis=0), axis=1)[np.diff(t) < 0.3].sum()
    scales = []
    for start in np.arange(t[0], t[-1] - 5.0, 1.0):
        w = (t >= start) & (t < start + 5.0)
        if w.sum() < 20 or np.linalg.norm(b[w] - b[w].mean(0), axis=1).max() < 0.5:
            continue
        scales.append((start, align(q[w], b[w], True, False)[0]))
    ss = np.array([v for _, v in scales]) if scales else np.array([np.nan])
    ends = (tr >= te[0]) & (tr <= tr[-1])
    gap = 1.0 - len(idx) / max(1, ends.sum())
    print(f"SCORE {a.label} length={length:.1f} sim3={np.sqrt((e3**2).mean()):.3f} sim3_max={e3.max():.3f} se3={np.sqrt((e**2).mean()):.3f} scale={s:.4f} "
          f"drift={np.nanmax(ss) / np.nanmin(ss):.3f} scale_p10={np.nanpercentile(ss, 10):.4f} scale_p90={np.nanpercentile(ss, 90):.4f} "
          f"yaw_rmse={np.sqrt((dy**2).mean()):.2f} yaw_end={dy[-1]:.2f} begin={te[0] - tr[0]:.1f} gap={100 * gap:.1f}%")
    if a.windows:
        for start, v in scales:
            print(f"  {start - tr[0]:6.1f} s  {v:.4f}")


if __name__ == "__main__":
    main()
