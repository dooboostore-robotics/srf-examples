"""python -m rl_pick_depth.test_env [cuda:0]"""
import sys

import mujoco
import numpy as np
import torch

from .env import RlPickDepthEnv
from .env_cfg import RlPickDepthEnvCfg

DEVICE = sys.argv[1] if len(sys.argv) > 1 else "cpu"


def make(**item):
    cfg = RlPickDepthEnvCfg()
    cfg.device, cfg.scene.num_envs = DEVICE, 32
    cfg.eye.noise = cfg.eye.holes = cfg.eye.edge = cfg.eye.clear = 0.0
    cfg.place_error = [0.0, 0.0, 0.0]
    cfg.start.near.share = cfg.start.turned = 0.0  # 벨트에 가까이서 시작하면 물건 앞을 벨트가 가린다
    for name, value in item.items():
        setattr(cfg.item, name, value)
    env = RlPickDepthEnv(cfg)
    env.reset()
    return env


def quaternion(frame):
    out = np.zeros(4)
    mujoco.mju_mat2Quat(out, frame.flatten())
    return out


def test_place_flows_with_the_belt():
    env = make()
    env.first_at[:], env.steps[:] = torch.tensor([0.3, 0.2, 0.5]), 50
    assert torch.allclose(env.place[:, 1], 0.2 + env.speed), "1 s 뒤에는 벨트가 1 s 간 만큼"


def test_the_camera_sees_the_item(**item):
    """물건을 카메라 앞 25 cm 에, 제 x 축이 앞을 보게 두면 가운데 화소가 그 앞면을 본다"""
    env = make(beside=0.0, **item)
    at, frame = env.eye_of(env.world.qpos)
    quat = torch.tensor(np.array([quaternion(one) for one in frame.cpu().double().numpy()]), dtype=torch.float, device=env.device)
    qpos, qvel, zero = env.world.qpos.clone(), torch.zeros_like(env.world.qvel), torch.zeros(env.num_envs, 3, device=env.device)
    env.items.put(qpos, qvel, at + frame[:, :, 0] * 0.25, quat, zero, zero)
    env.world.set_state(torch.ones(env.num_envs, dtype=torch.bool, device=env.device), qpos, qvel)
    env.eye.origin[:] = 0
    before = env.world.field("geom_dataid").clone() if item else None
    seen = env.look()[:, 0, env.cfg.eye.height // 2, env.cfg.eye.width // 2] * env.cfg.eye.far
    off = seen - (0.25 - env.items.half[:, 0])
    # 스캔한 것은 앞면이 감싸는 상자보다 조금 안쪽이다
    assert (off > -0.01).all() and (off < (0.03 if item else 0.01)).float().mean() > 0.9, off
    assert before is None or (env.world.field("geom_dataid") == before).all(), "본 뒤에는 빈 조각 자리가 돌아온다"


if __name__ == "__main__":
    test_place_flows_with_the_belt()
    test_the_camera_sees_the_item()
    if DEVICE != "cpu":
        test_the_camera_sees_the_item(scan_share=1.0)
    print("ok")
