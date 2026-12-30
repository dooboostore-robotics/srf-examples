"""rl_pick 보상 — 손끝이 물건에 다가가 두 손가락으로 쥐고 드는 데까지 '얼마나 왔나' (progress) 가 주 신호, 다 들면 한 번 크게. 무게는 env_cfg.py 의 RewardsCfg."""
import torch
from srf_gym.common_terms import action_change
from srf_gym.terms import RewardTerm


def reached(env):
    """얼마나 왔나 (0 – 18). 가까이 · 손을 맞춰 · 쥐고 · 든다. 놓치거나 물러나면 줄어든다."""
    near, close = 1 - torch.tanh(env.distance / 0.15), 1 - torch.tanh(env.distance / 0.03)
    held = env.held.float()
    return 2 * near + 2.5 * near * (1 - env.crossing) + 0.5 * near * env.down + 2 * close * (1 - env.crossing) + 3 * held + 7.5 * held * (env.rise / env.cfg.lift).clamp(0, 1)


def progress(env):
    return env.progress


def picked(env):
    return env.picked


def deep(env):
    return env.picked * ((env.inside + 0.005) / 0.02).clamp(0, 1)


def dropped(env):
    return env.dropped


def lifted(env):
    return env.lifted


def early(env):
    return env.lifted * (1 - env.steps / env.max_steps)


def idle(env):
    return torch.full((env.num_envs,), env.dt, device=env.device)


def bump(env):
    return env.bumped * ~env.carrying * env.dt


def scrape(env):
    return env.scraped * ~env.carrying * env.dt


def hit(env):
    """벨트 · 난간을 누른 힘 (10 N 까지는 봐준다, 100 N 이 1)."""
    return ((env.hardest - 10) / 90).clamp(0, 2) * ~env.carrying


def outside(env):
    return env.outside * ~env.carrying * env.dt


def lost(env):
    return env.lost


def reward_terms(weights):
    return [RewardTerm(term.__name__, getattr(weights, term.__name__), term) for term in (progress, picked, deep, lifted, early, dropped, idle, bump, scrape, hit, outside, lost, action_change)]
