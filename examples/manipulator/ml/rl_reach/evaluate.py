"""rl_reach 채점: 목표마다 3 초. 도착 = 끝에서 손끝 5 mm · 숙인 각 3° 안.
  inverse   역기구학으로 관절을 풀어 곧게 가는 상대
"""
import math

import torch
from srf_gym.evaluate import BaseEvaluation, random, summary, zero
from srf_gym.report import Measure

from .env import inverse


def by_inverse(env):
    def act(obs):
        off = inverse(env.target) - env.wanted
        return (off / env.dt / env.cfg.action.speed).clamp(-1, 1)
    return act


class RlReachEvaluation(BaseEvaluation):
    fields = {"arrived": Measure(1, "%"), "distance": Measure(-1, "mm"), "pitch": Measure(-1, "°"), "seconds": Measure(-1, "s"), "fastest": Measure(-1, "rad/s"), "touched": Measure(-1, "s")}  # 글은 lang/
    headline = ("arrived",)
    main = ["Train/mean_reward", "evaluate/arrived", "evaluate/distance", "evaluate/pitch", "evaluate/seconds", "Policy/mean_std", "Perf/total_fps"]
    baselines = {"zero": zero, "random": random, "inverse": by_inverse}

    def begin(self):
        env = self.env
        self.totals = {name: torch.zeros(env.num_envs, device=env.device) for name in self.fields}
        self.late = torch.zeros(env.num_envs, device=env.device)

    def measure(self, alive, going):
        env, t = self.env, self.totals
        close = (env.distance < 0.005) & (env.pitch_error.abs() < math.radians(3))
        since = (env.steps - 1) % env.period + 1  # 이 목표를 받은 뒤 걸음
        self.late = torch.where(close, self.late, since * env.dt)  # 마지막으로 벗어나 있던 때
        t["fastest"] = torch.where(going, torch.maximum(t["fastest"], env.world.qvel[:, env.arm_v].abs().amax(1)), t["fastest"])
        t["touched"] += env.touched * going * env.dt
        end = going & (since == env.period - 1)  # 마지막 목표의 끝 걸음은 벌써 새 판이라 한 걸음 앞에서 잰다
        t["arrived"] += end * close * 0.5  # 목표 둘의 평균
        t["distance"] += end * env.distance * 1000 * 0.5
        t["pitch"] += end * env.pitch_error.abs().rad2deg() * 0.5
        t["seconds"] += end * self.late * 0.5
        self.late = torch.where(end, 0.0, self.late)

    def finish(self):
        return self.totals

    def curves(self, result):
        return {f"evaluate/{name}": value for name, value in summary(result).items()}
