"""rl_nav 보상 — 길 따라 나아간 거리가 주 신호, 나머지는 작은 벌점, 닿음과 도착은 한 번.

  크기 (한 걸음 0.1 s, 가장 빠를 때 0.26 m/s): progress ≈ +0.26 · off_path 는 0.1 m 벗어나 −0.01 · near −0.1 · action_change 는 범위의 반만큼 바꿔 −0.05.
길이 막혀 서서 기다리는 동안 (env.waiting) 은 벌이 없다: 다시 계획하기를 켠 때만 있다.
항마다의 합이 끝난 판에서 reward/<이름> 으로 기록된다. 무게는 env_cfg.py 의 RewardsCfg.
"""
from srf_gym.terms import RewardTerm


def progress(env):
    """이번 걸음에 길을 따라 나아간 거리. 앞뒤로 흔들면 0 이 된다."""
    return env.advance


def off_path(env):
    return env.off_path * env.dt * ~env.waiting


def near(env):
    return (env.clearance < env.cfg.rewards.near_distance) * env.dt * ~env.waiting


def contact(env):
    return env.hit


def action_change(env):
    half = (env.actions.high - env.actions.low) / 2
    return ((env.action - env.previous) / half).square().sum(1)


def arrive(env):
    return env.arrived & ~env.hit


def reward_terms(weights):
    return [RewardTerm(term.__name__, getattr(weights, term.__name__), term) for term in (progress, off_path, near, contact, action_change, arrive)]
