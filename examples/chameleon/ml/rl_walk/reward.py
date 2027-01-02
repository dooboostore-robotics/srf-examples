"""What is good and what is not. The weights are in env_cfg.py (RewardsCfg)."""
import torch
from srf_gym import common_terms
from srf_gym.terms import RewardTerm


def alive(env):
    return torch.full_like(env.command, env.dt)


def forward(env):
    """As fast as it was told. Faster counts no more. Told to stand: each 5 cm/s is as bad as walking is good"""
    speed = env.velocity[:, 0]
    return torch.where(env.command > 0, (speed / env.command.clamp(min=0.01)).clamp(-1.0, 1.0), (1.0 - env.velocity[:, :2].norm(dim=1) / 0.05).clamp(-1.0, 1.0)) * env.dt


def passed(env):
    """All four feet are past one more thing"""
    return env.newly_passed


def fell(env):
    return env.fallen | env.board_dead


def board(env):
    return (env.board - env.cfg.rewards.board_limit).clamp(min=0).sum(1) * env.dt


def motor(env):
    return (env.load.abs() - env.cfg.rewards.motor_limit).clamp(min=0).sum(1) * env.dt


def push(env):
    """Feet that push against each other: what they push to the side in all, less what moves the body"""
    side = env.foot_force[..., :2] * env.grounded[..., None]
    return (side.norm(dim=2).sum(1) - side.sum(1).norm(dim=1)) / 10.0 * env.dt


def touch(env):
    return env.self_touch * env.dt


def slip(env):
    return (env.foot_speed * env.grounded).sum(1) / 0.1 * env.dt


def turned(env):
    return env.heading.abs() / 0.2 * env.dt


def power(env):
    return env.board.sum(1) * env.dt


def action_change(env):
    return common_terms.action_change(env) * env.dt


def reward_terms(weights):
    return [RewardTerm(term.__name__, getattr(weights, term.__name__), term) for term in (alive, forward, passed, fell, board, motor, push, touch, slip, turned, power, action_change)]
