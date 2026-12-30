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
        height, quat, _ = items.resting(torch.full((env.num_envs,), pose))
        up = matrix(quat)[:, 2].abs()  # 물건의 축마다 위로 얼마나
        x, y, z = items.half.unbind(1)
        low = torch.where(items.boxy, up[:, 0] * x + up[:, 1] * y + up[:, 2] * z, x * (1 - up[:, 2] ** 2).clamp(min=0).sqrt() + z * up[:, 2])
        assert (low - height).abs().max() < 1e-4


def test_target_keeps_the_limits_of_the_robot(env):
    """아무 행동이나 해도 목표의 빠르기와 가속이 한계 안"""
    cfg, before = env.cfg.action, env.rate.clone()
    for _ in range(40):
        env.step(2 * torch.rand(env.num_envs, 8) - 1)
        going = env.steps > 1
        assert ((env.rate - before).abs() * going[:, None]).max() <= cfg.acceleration * env.dt + 1e-5
        assert env.rate.abs().max() <= cfg.joint_delta / env.dt + 1e-5
        assert ((env.target >= env.lower - 1e-6) & (env.target <= env.upper + 1e-6)).all()
        before = env.rate.clone()


if __name__ == "__main__":
    torch.manual_seed(0)
    world = make()
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test(world)
            print(name, "ok")
