"""rl_pick 환경의 시험 (GPU 없이): python -m rl_pick.test_env. world/out 이 있어야 한다 (README)."""
import mujoco
import numpy as np
import torch

from .env import ARM, ROBOT, RlPickEnv
from .env_cfg import RlPickEnvCfg
from .kinematics import matrix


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
