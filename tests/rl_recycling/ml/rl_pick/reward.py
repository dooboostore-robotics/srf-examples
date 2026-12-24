"""rl_pick 보상 — 손끝이 참 쥘 자리에 가까워지는 것이 주 신호, 다 들었으면 한 번 크게, 밀기 · 닿기 · 떨림은 벌점.
항마다의 합이 끝난 판에서 reward/<이름> 으로 기록된다. 무게는 env_cfg.py 의 RewardsCfg.
"""
import torch
from srf_gym.terms import RewardTerm

APPROACH, CLOSE, LIFT, CARRY = range(4)  # 한 판의 단계. 정책은 APPROACH 에서만 움직인다


def closer(env):
    return env.closer


def lifted(env):
    return env.done & env.lifted


def pushed(env):
    return env.push


def touch(env):
    return env.touched * env.dt


def action_change(env):
    scale = torch.tensor([env.cfg.action.joint_delta] * 4 + [1.0], device=env.device)
    return (((env.action - env.previous) / scale).square().sum(1)) * (env.phase == APPROACH)


def reward_terms(weights):
    return [RewardTerm(term.__name__, getattr(weights, term.__name__), term) for term in (closer, lifted, pushed, touch, action_change)]
