"""rl_reach 보상 — 손끝이 목표에 가까울수록, 숙인 각이 맞을수록. 떨림과 작업대에 닿기는 벌점. 무게는 env_cfg.py 의 RewardsCfg."""
import torch
from srf_gym.common_terms import action_change
from srf_gym.terms import RewardTerm


def distance(env):
    return env.distance * env.dt


def near(env):
    return torch.exp(-((env.distance / 0.02) ** 2)) * env.dt


def pitch(env):
    return env.pitch_error.abs() * env.dt


def level(env):
    return torch.exp(-((env.distance / 0.02) ** 2) - (env.pitch_error / 0.1) ** 2) * env.dt


def touch(env):
    return env.touched * env.dt


def reward_terms(weights):
    return [RewardTerm(term.__name__, getattr(weights, term.__name__), term) for term in (distance, near, pitch, level, touch, action_change)]
