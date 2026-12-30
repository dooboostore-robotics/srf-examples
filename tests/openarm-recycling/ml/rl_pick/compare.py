"""배울 세상의 물리가 벨트 줄과 같은가: 벨트 줄이 적은 집기에서 모터가 받은 목표를 배울 세상에 그대로 주고 팔 · 손가락 · 물건이 간 곳을 견준다.
  python -m rl_pick.compare <녹화 (확장자 없이)> … [--device cuda:0]      첫 로봇의 왼팔이 한 것만 (배울 세상의 팔이 그 팔이다)
"""
import argparse

import numpy as np
import torch

from .env import RlPickEnv
from .env_cfg import RlPickEnvCfg
from .recording import BOX, LineRecording

ARM, FRICTION = "robot/openarm_left_", 0.9


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recordings", nargs="+")
    parser.add_argument("--device", default="cuda:0")
    args = parser.parse_args()
    probe_cfg = RlPickEnvCfg()
    probe_cfg.device, probe_cfg.scene.num_envs = "cpu", 1
    probe = RlPickEnv(probe_cfg)

    def tip(joints):
        qpos = probe.qpos0.repeat(len(joints), 1)
        qpos[:, probe.arm_q] = torch.tensor(np.ascontiguousarray(joints))
        return (probe.tip_of(qpos)[0] @ probe.base_frame.T + probe.base_at).numpy()

    runs = [LineRecording(path) for path in args.recordings]
    picks = [(run, one) for run in runs for one in run.attempts(ARM, tip) if len(run.items[one.item]["shapes"]) == 1]
    cfg = RlPickEnvCfg()
    cfg.device, cfg.scene.num_envs = args.device, len(picks)
    env = RlPickEnv(cfg)
    env.reset()
    n, device = len(picks), env.device
    tensor = lambda value: torch.tensor(np.asarray(value), dtype=torch.float, device=device)
    boxy = torch.tensor([run.items[one.item]["shapes"][0]["type"] == BOX for run, one in picks], device=device)
    half = []
    for run, one in picks:
        size = run.items[one.item]["shapes"][0]["size"]
        half.append(size if run.items[one.item]["shapes"][0]["type"] == BOX else [size[0], size[0], size[1]])
    half, mass = tensor(half), tensor([run.items[one.item]["mass"] for run, one in picks])
    qpos, qvel = env.qpos0.repeat(n, 1), torch.zeros(n, env.world.model.nv, device=device)
    lead = 100  # 줄: 닫기 1 s 앞에서 시작한다
    for body, mine in ((env.items.bodies[0], ~boxy), (env.items.bodies[1], boxy)):
        body.form(mine, half)
        body.load(mine, half, boxy, mass, torch.full((n,), FRICTION, device=device))
        body.weigh(torch.ones(n, dtype=torch.bool, device=device), mine)
    columns = env.arm_q + env.finger_q
    for i, (run, one) in enumerate(picks):
        row, joints, body = one.close - lead, run.joints(ARM), env.items.bodies[int(boxy[i])]
        qpos[i, columns], qvel[i, env.arm_v] = tensor(run.motor[row, joints, 0]), tensor(run.motor[row, joints[:7], 1])
        pose, middle = run.item(one.item), run.middle(one.item)
        qpos[i, body.q : body.q + 7] = tensor(np.r_[middle[row], pose[row, 3:]])
        qvel[i, body.v : body.v + 3] = tensor((middle[row] - middle[row - 5]) / (5 * run.dt))
        # 도는 빠르기 (물건 좌표): 앞 방향의 켤레 × 지금 방향
        a, b = pose[row - 5, 3:], pose[row, 3:]
        turned = np.r_[a @ b, a[0] * b[1:] - b[0] * a[1:] - np.cross(a[1:], b[1:])]
        qvel[i, body.v + 3 : body.v + 6] = tensor(2 * turned[1:] * np.sign(turned[0]) / (5 * run.dt))
    env.world.set_state(torch.ones(n, dtype=torch.bool, device=device), qpos, qvel)
    steps = lead + 220
    speed = 0.10
    arm_off, finger_off, item_off = [], [], []
    for k in range(1, steps):
        for i, (run, one) in enumerate(picks):
            told = tensor(run.motor[min(one.close - lead + k, len(run.time) - 1), run.joints(ARM), 2])
            env.world.ctrl[i, env.arm_u + env.finger_u] = told
        env.world.qpos[:, env.belt_q], env.world.qvel[:, env.belt_v] = -speed * 0.01, speed
        env.world.step(5)
        now = env.world.qpos.cpu().numpy()
        rows = [min(one.close - lead + k, len(run.time) - 1) for run, one in picks]
        arm_off.append([np.abs(now[i, env.arm_q] - run.motor[row, run.joints(ARM)[:7], 0]).max() for i, ((run, one), row) in enumerate(zip(picks, rows))])
        finger_off.append([abs(now[i, env.finger_q[0]] - run.motor[row, run.joints(ARM)[7], 0]) for i, ((run, one), row) in enumerate(zip(picks, rows))])
        item_off.append([np.linalg.norm(now[i, (env.items.bodies[int(boxy[i])]).q :][:3] - run.middle(one.item)[row]) for i, ((run, one), row) in enumerate(zip(picks, rows))])
    arm_off, finger_off, item_off = map(np.array, (arm_off, finger_off, item_off))
    print("집기마다: 물건 · 벨트 줄에서 들었나 · 배울 세상에서 들었나 · 관절의 차이 (가장 큰 rad) · 손가락 (끝, mm) · 물건 자리 (닫기 앞 가장 큰 · 끝, mm)")
    same = 0
    for i, (run, one) in enumerate(picks):
        body = env.items.bodies[int(boxy[i])]
        up = bool(now[i, body.q + 2] - run.middle(one.item)[one.close, 2] > 0.08)
        same += up == one.lifted
        print(f"{run.path.name} {one.item:3d} {run.items[one.item]['variant']:20s} {one.lifted!s:5} {up!s:5} {arm_off[:, i].max():.4f}  {finger_off[-1, i] * 1000:6.2f}  {item_off[:lead, i].max() * 1000:6.1f} {item_off[-1, i] * 1000:6.1f}")
    print(f"같은 결과 {same} / {n} · 관절 차이의 가운데 값 {np.median(arm_off.max(0)):.4f} rad")


if __name__ == "__main__":
    main()
