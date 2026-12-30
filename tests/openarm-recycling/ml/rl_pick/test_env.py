"""rl_pick 환경의 시험 (GPU 없이): python -m rl_pick.test_env. world/out 이 있어야 한다 (README)."""
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import torch

from .env import ARM, ROBOT, RlPickEnv, make_model
from .env_cfg import RlPickEnvCfg
from .kinematics import matrix
from .scan import ScanSet


def make(n=64):
    cfg = RlPickEnvCfg()
    cfg.device, cfg.scene.num_envs = "cpu", n
    env = RlPickEnv(cfg)
    env.reset()
    return env


def test_tip_is_that_of_mujoco(env):
    model, data = env.world.model, mujoco.MjData(env.world.model)
    for i in range(8):
        data.qpos[:] = env.world.qpos[i].numpy()
        mujoco.mj_kinematics(model, data)
        there = env.base_at.numpy() + env.base_frame.numpy() @ env.tip[i].numpy()
        assert np.abs(there - data.body(f"{ROBOT}hand_tcp").xpos).max() < 1e-5


def test_items_rest_on_the_belt(env):
    """놓인 물건의 가장 낮은 곳이 벨트의 윗면이고, 넓은 면으로 눕는다"""
    items = env.items
    for pose in (0.3, 2.0):
        height, quat, _ = items.resting.resting(torch.full((env.num_envs,), pose))
        up = matrix(quat)[:, 2].abs()  # 물건의 축마다 위로 얼마나
        x, y, z = items.half.unbind(1)
        low = torch.where(items.boxy, up[:, 0] * x + up[:, 1] * y + up[:, 2] * z, x * (1 - up[:, 2] ** 2).clamp(min=0).sqrt() + z * up[:, 2])
        assert (low - height).abs().max() < 1e-4


def test_the_other_item_does_not_overlap(env):
    """옆의 물건은 벨트를 따라 떨어져 놓인다: 두 물건이 새 판에서 겹치지 않는다"""
    env.reset()
    items, (a, b) = env.items, env.items.bodies
    near = items.beside
    assert near.any() and not near.all()
    gap = (env.world.qpos[:, a.q : a.q + 2] - env.world.qpos[:, b.q : b.q + 2]).norm(dim=1)[near]
    least = (torch.minimum(items.half[:, 0], items.half[:, 1]) + torch.minimum(items.other_half[:, 0], items.other_half[:, 1]))[near]
    assert (gap > torch.minimum(least, torch.minimum(items.half[:, 2], items.other_half[:, 2])[near])).all()


def test_near_starts_have_the_item_between_the_fingers(env):
    """가까운 시작: 손이 물건의 좁은 쪽과 나란하고, 물건이 손 안이나 바로 아래에 있다"""
    env.reset()
    near = env.near
    facing = (env.tip_frame[:, 0, 1].abs() > 0.8)[near & env.items.resting.oblong()]
    assert facing.numel() and facing.float().mean() > 0.9, "긴 상자는 많이 돌린 손에서"
    assert near.any() and not near.all()
    aside = ((env.item_at - env.tip) * env.tip_frame[:, :, 1]).sum(1).abs()[near]  # 닫는 방향으로 비킨 만큼
    assert env.crossing[near].max() < 0.25 and aside.max() < 0.02, (env.crossing[near].max(), aside.max())


def test_scanned_items_hang_on_their_center(env):
    """스캔한 물건 (조각 메시) 을 더한 세상: 조각 자리가 다 있고, 무게중심이 몸의 원점이다 (어긋나면 스스로 구른다)"""
    corners = [(x, y, z) for x in (-0.03, 0.03) for y in (-0.03, 0.03) for z in (0.0, 0.05)]
    faces = [(1, 2, 4), (1, 4, 3), (5, 7, 8), (5, 8, 6), (1, 5, 6), (1, 6, 2), (3, 4, 8), (3, 8, 7), (1, 3, 7), (1, 7, 5), (2, 6, 8), (2, 8, 4)]
    with tempfile.TemporaryDirectory() as folder:
        for piece, down in enumerate((0.0, 0.05)):
            (Path(folder) / "cube").mkdir(exist_ok=True)
            lines = [f"v {x} {y} {z - down}" for x, y, z in corners] + [f"f {a} {b} {c}" for a, b, c in faces]
            (Path(folder) / f"cube/piece_{piece}.obj").write_text("\n".join(lines))
        (Path(folder) / "items.yaml").write_text("cube: {split: train, kind: paper, size: [0.06, 0.06, 0.1], mass: 0.02, pieces: 2}\n")
        scans = ScanSet(folder, "train")
        model, shape = make_model(RlPickEnv.folder / env.cfg.scene.path / "world.xml", scans), scans.rows()[0][2]
    body = model.body("item_scan")
    assert body.geomnum[0] == 2 and np.abs(body.ipos).max() == 0
    assert shape == "box" and model.opt.noslip_iterations == 0


def test_target_keeps_the_limits_of_the_robot(env):
    """아무 행동이나 해도 목표의 빠르기와 가속이 한계 안"""
    env.reset()
    before = env.rate.clone()
    for _ in range(40):
        env.step(2 * torch.rand(env.num_envs, 8) - 1)
        going = env.steps > 1
        assert ((env.rate - before).abs() * going[:, None] <= env.acceleration * env.dt + 1e-5).all()
        assert (env.rate.abs() <= env.cfg.action.speed * env.limit + 1e-5).all()
        assert ((env.target >= env.lower - 1e-6) & (env.target <= env.upper + 1e-6)).all()
        before = env.rate.clone()


if __name__ == "__main__":
    torch.manual_seed(0)
    world = make()
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test(world)
            print(name, "ok")
