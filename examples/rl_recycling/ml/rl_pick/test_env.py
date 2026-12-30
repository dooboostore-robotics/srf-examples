"""ml/ 에서, libs/srf-gym/.venv 의 파이썬으로: python -m unittest rl_pick.test_env   (world/out 이 있어야 한다)"""
import json
import math
import re
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np
import torch
from srf_gym.evaluate import summary
from srf_gym.export import export
from srf_gym.registry import Task
from srf_gym.train import Trainer

from .command import RlPickCommand
from .env import forward, inverse
from .evaluate import RlPickEvaluation, straight
from .reward import APPROACH

TASK = Task("rl_pick")
AGENT = TASK.cfgs()[1]


def make(num_envs, device="cpu"):
    cfg, _ = TASK.cfgs(play=True)
    cfg.scene.num_envs, cfg.device = num_envs, device
    return TASK.env(cfg)


def rollout(env, act):
    return RlPickEvaluation(env).rollout(act)


def exact(env):
    """본 자리 = 참 자리."""
    env.look = lambda: [torch.zeros(env.num_envs, device=env.device)] * 2
    return env


def observe(raw):
    """samples.json 의 원본값만 보고 env.py 맨 위 설명대로 다시 만든 관측 (C++ 이 할 일). 환경 코드를 쓰지 않고 URDF 의 길이를 하나씩 돌린다."""
    q = [raw["joint_states"][f"joint{k}"] for k in range(1, 5)]
    r, z, pitch = 0.0, 0.0, 0.0
    for angle, (dx, dz) in zip(q[1:], ((0.024, 0.128), (0.124, 0.0), (0.126, 0.0))):
        pitch += angle
        r, z = r + dx * math.cos(pitch) + dz * math.sin(pitch), z - dx * math.sin(pitch) + dz * math.cos(pitch)
    tip = (-0.092 + 0.012 + r * math.cos(q[0]), r * math.sin(q[0]), 0.091 + 0.017 + 0.0595 + z)
    return [*q, raw["joint_states"]["gripper_left_joint"], *(g - t for g, t in zip(raw["grasp"], tip)), pitch, raw["since_seen"], *raw["previous_action"]]


class PickEnvTest(unittest.TestCase):
    def test_arm_geometry_is_the_model(self):
        env = make(12)
        env.reset()
        for i in range(12):
            m, d = env.world.model, env.world.data[i]
            mujoco.mj_kinematics(m, d)
            base, tip = m.body("base_link").id, m.body("end_effector_link").id
            self.assertTrue(np.allclose(d.xmat[base].reshape(3, 3).T @ (d.xpos[tip] - d.xpos[base]), env.tip[i, :3], atol=1e-5))
        joints, reached = inverse(env.tip)
        self.assertTrue(reached.all() and torch.allclose(forward(joints), env.tip, atol=1e-5))

    def test_straight_descent_picks_when_it_knows_the_place(self):
        """두 번째 판도 첫 판과 같다 (되돌리기가 새지 않는다), 물건은 무게가 있다."""
        env = exact(make(24))
        for _ in range(2):
            self.assertGreaterEqual(summary(rollout(env, straight(env)))["lifted"], 0.9)
        floating = env.world.field("body_gravcomp")[:, env.item_body]
        self.assertTrue((floating.gather(1, env.kind[:, None]) == 0).all() and (floating.sum(1) == len(env.shapes) - 1).all())

    def test_straight_descent_misses_when_the_place_is_far_off(self):
        env = make(24)
        env.look = lambda: [torch.full((24,), -0.03), torch.zeros(24)]
        self.assertLess(summary(rollout(env, straight(env)), ~env.lying)["lifted"], 0.2)

    def test_joint_limits_are_the_apps(self):
        """학습이 자르는 관절 한계 (모델에서 읽음) = 앱이 자르는 한계."""
        app = (Path(__file__).parents[2] / "engine/nodes/mission/mission_policy.hpp").read_text()
        env = make(1)
        for name, mine in (("kArmLower", env.lower), ("kArmUpper", env.upper)):
            theirs = [float(v) for v in re.search(name + r"\{([^}]*)\}", app)[1].split(",")]
            self.assertTrue(np.allclose(mine, theirs, atol=1e-4), name)

    def test_policy_moves_the_arm_only_while_approaching(self):
        env = make(12)
        env.reset()
        env.step(torch.tensor([[0.0, 0, 0, 0, 1.0]] * 12))  # 닫아라
        self.assertTrue((env.phase != APPROACH).all())
        target = env.target.clone()
        env.step(torch.tensor([[1.0, 1, 1, 1, -1.0]] * 12))
        self.assertTrue(torch.equal(env.target, target))

    def test_policy_folder(self):
        """견본의 원본값만으로 관측이 다시 나온다."""
        env = make(12)
        with tempfile.TemporaryDirectory() as folder:
            export(Trainer(env, AGENT, folder).policy, env, TASK, 1, 0, folder)
            samples = json.loads((Path(folder) / "samples.json").read_text())
        self.assertTrue(any(any(s["raw"]["previous_action"]) for s in samples))
        for sample in samples:
            self.assertTrue(np.allclose(observe(sample["raw"]), sample["observation"], atol=1e-5))

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA 없음")
    def test_cpu_and_warp_agree(self):
        """같은 장면에서 닫을 자리에 섰을 때의 손끝 · 물건 자리가 같고, GPU 에서도 집는다."""
        def roll(device):
            env, draw = exact(make(24, device)), torch.Generator().manual_seed(5)
            env.uniform = lambda low, high, *shape: (low + (high - low) * torch.rand(24, *shape, generator=draw)).to(device)
            env.command.sample = lambda k, _: [v if v is None else v.to(device) for v in RlPickCommand.sample(env.command, k, draw)]
            env.reset()
            act = straight(env)
            for _ in range(24):
                env.step(act(None))
            return torch.cat([env.tip[:, :3], env.item], 1).cpu(), env
        (a, _), (b, warp) = roll("cpu"), roll("cuda:0")
        round_or_standing = ~(warp.lying & (warp.thin[warp.kind] > 0)).cpu()  # 누운 종이팩의 바닥 면은 장치마다 다른 난수다
        gap = (a - b).abs()[round_or_standing]
        self.assertLess(float(gap[:, :3].max()), 0.002)
        self.assertLess(float(gap[:, 3:].median()), 0.002)
        self.assertGreaterEqual(summary(rollout(warp, straight(warp)))["lifted"], 0.9)
        self.assertEqual(warp.world.overflowed(), 0)


if __name__ == "__main__":
    unittest.main()
