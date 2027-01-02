"""python -m unittest rl_walk.test_env (in ml/, with libs/srf-gym/.venv): does the task say what the physics says?"""
import unittest

import mujoco
import torch

from .env import LEGS, RlWalkEnv
from .env_cfg import RlWalkEnvCfg


def make(worlds=8, level=1.0):
    cfg = RlWalkEnvCfg()
    cfg.scene.num_envs, cfg.course.start_level, cfg.course.pit = worlds, level, 0.5
    env = RlWalkEnv(cfg)
    env.reset()
    return env


class RlWalk(unittest.TestCase):
    def test_sizes(self):
        obs = make(2).observe()
        self.assertEqual(obs["policy"].shape, (2, 389))
        self.assertTrue(torch.isfinite(obs["policy"]).all() and torch.isfinite(obs["critic"]).all())

    def test_feet_are_where_the_physics_has_them(self):
        env = make(4)
        for _ in range(10):
            env.step(env.uniform(-0.3, 0.3, 16))
        for i, data in enumerate(env.world.data):
            model = env.world.model
            mujoco.mj_kinematics(model, data)
            for k, leg in enumerate(LEGS):
                self.assertLess((env.tips[i, k] - torch.tensor(data.body(f"{leg}_foot_link").xpos)).norm(), 0.002)

    def test_heights_are_those_of_the_boxes(self):
        env = make(8)
        points = torch.stack([env.uniform(0.3, 6.0, 200), env.uniform(-0.4, 0.4, 200)], -1)
        high = env.floor(points)
        self.assertGreater(high.max(), 0.9)
        model, worst = env.world.model, 0
        for i, data in enumerate(env.world.data):
            for name, value in env.world.used.items():
                getattr(model, name)[:] = value[i]
            mujoco.mj_kinematics(model, data)
            for p, h in zip(points[i].tolist(), high[i].tolist()):
                hit = mujoco.mj_ray(model, data, [p[0], p[1], 3.0], [0, 0, -1.0], [1, 0, 0, 0, 0, 0], 1, -1, None)
                worst += abs(3.0 - hit - h) > 0.002
        self.assertLess(worst, 8)  # of 1600: on an edge

    def test_it_stands(self):
        env = make(8)
        for _ in range(75):
            _, _, terminated, _, _ = env.step(torch.zeros(8, 16))
            self.assertFalse(terminated.any())
        self.assertTrue(env.grounded.all())
        self.assertLess(env.board.max(), 3.6)
        model = env.world.model
        weight = 9.81 * (model.body_subtreemass[model.body("base_footprint").id] + env.world.field("body_mass")[:, env.plate] - env.default["body_mass"][env.plate])
        self.assertLess((env.foot_force[..., 2].sum(1) + weight).abs().max(), 1.0)  # N

    def test_the_protection_holds_the_boards(self):
        """Targets that jump about. It looks 50 times a second and the motors hear of it later, so it cannot hold them below 4.5 A for all of the time: without it they would give far more"""
        def over(limit):
            env, most = make(32), []
            env.cfg.rewards.board_limit, env.cfg.board_off = limit, [100.0, 1.0]
            for _ in range(60):
                env.step(env.uniform(-1, 1, 16)), most.append(env.board.amax(1))
            return (torch.cat(most) > 4.5).float().mean().item()
        with_it, without = over(3.6), over(100.0)
        self.assertLess(with_it, 0.12)           # measured: 0.08
        self.assertGreater(without, 3 * with_it)  # 0.38

    def test_what_it_learns_on(self):
        """It can get over the first flight in the time it has, from wherever it begins. Going up and down have a level each"""
        env = make(300, level=0.0)
        command, course = env.cfg.command, env.cfg.course
        told = sum(command.speed) / 2 * (1 - command.stand) * env.cfg.episode_length_s
        env.cfg.course.pit = 1.0
        env.lay(torch.ones(300, dtype=torch.bool))
        near = env.ends[:, 0] < told
        self.assertTrue(near[(env.kind < 2) | (env.kind == 3)].all())
        self.assertGreater(near[env.kind == 2].float().mean(), 0.35)  # from the far side of the bottom it is only the way there
        self.assertTrue((env.begins == env.kind).all())
        env.level[:], env.passed[:] = course.levels, 1
        env.lay(torch.ones(300, dtype=torch.bool))
        self.assertLess(env.level.float().mean(), 0.7 * course.levels)  # at the top: anywhere again

    def test_it_stands_on_a_box(self):
        env = make(2)
        env.boxes[:], env.rounds[..., 3] = torch.tensor([0.0, 0.0, 0.0, 0.1, 0.1, -1.0]), -1.0
        env.boxes[:, 0] = torch.tensor([0.0, 0.0, 0.0, 1.0, 1.0, 0.1])
        env.write_boxes()
        everyone = torch.ones(2, dtype=torch.bool)
        env.start[:] = 0.1
        env.place_body(everyone)
        for _ in range(25):
            env.step(torch.zeros(2, 16))
        self.assertTrue((env.place[:, 2] > 0.19).all(), env.place)

    def test_a_pit(self):
        """From each place it begins at: two flights of ten, and nothing else than what lies about between. In a field no steps at all"""
        env = make(64)
        way = torch.cartesian_prod(torch.arange(0.5, 5.0, 0.05), torch.arange(-0.25, 0.26, 0.05)).expand(64, -1, 2)
        self.assertGreater((env.floor(way) > 0.005).float().mean(1)[env.begins == 3].min(), 0.03)  # a field: things are always in its way
        env.boxes[:, 80:, 5], env.rounds[..., 3] = -1.0, -1.0
        x = torch.arange(0.0, 14.0, 0.005)
        high = env.floor(torch.stack([x, 0 * x], 1).expand(64, -1, 2))
        for i in (env.begins >= 0).nonzero().flatten().tolist():
            change, before = high[i].diff(), x[1:] < env.ends[i, 1] + 0.02
            up, down = int(((change > 0.01) & before).sum()), int(((change < -0.01) & before).sum())
            self.assertEqual((up, down), {0: (0, 20), 1: (10, 10), 2: (20, 0), 3: (0, 0)}[int(env.begins[i])])
            self.assertAlmostEqual(high[i, 0].item(), env.start[i].item(), delta=0.001)
        self.assertEqual(set(env.begins.tolist()), {-1, 0, 1, 2, 3})


if __name__ == "__main__":
    unittest.main()
