"""rl_pick 채점: 물건 여섯 모양 × 서고 누움에서 고르게 한 판씩. 자리 오차는 env_cfg.py 의 error 그대로.
  straight 곧게 내려가기 · best 쥘 자리를 baseline.beyond 만큼 멀리 곧게 · sweep 그 상수를 훑는다
  env.seed=2                                                  마지막 숫자 (고를 때는 안 쓴다)
  env.error.standing.bias=[0.02,0] env.error.standing.sigma=[0,0]   본 자리를 똑같이 틀리게 (누운 것은 lying)
"""
import math

import torch
from srf_gym.evaluate import BaseEvaluation, summary

from .env import SHOULDER_X, inverse
from .reward import APPROACH


def straight(env, beyond=(0.0, 0.0)):
    """견줄 상대: 미션이 준 쥘 자리로 손끝을 곧게, 손목 각은 고르게 바꾸며 내려가 선다 (examples/rl_recycling 의 곧은 내리기).
    beyond: 쥘 자리를 팔 방향으로 이만큼 멀리 잡는다 (선 것, 누운 것. m)."""
    k = env.cfg.mission
    steps = math.ceil(k.pre_grasp / k.descend_speed * env.rate_hz)
    beyond = torch.tensor(beyond, device=env.device)

    def goal():
        toward = env.grasp[:, :2] - torch.tensor([SHOULDER_X, 0.0], device=env.device)
        far = beyond[env.lying.long()][:, None] * toward / toward.norm(dim=1, keepdim=True)
        return torch.cat([env.grasp[:, :2] + far, env.grasp[:, 2:], env.pitch[:, None]], 1)

    def act(obs):
        part = ((env.steps + 1) / steps).clamp(max=1.0)[:, None]
        joints = inverse(env.above + part * (goal() - env.above))[0]
        delta = (joints - env.target) / env.cfg.action.joint_delta
        settled = env.steps >= steps + 5  # 0.25 s 서 있는다
        return torch.cat([delta, torch.where(settled, 1.0, -1.0)[:, None]], 1)
    return act


def sweep(env):
    evaluation = RlPickEvaluation(env)
    for beyond in (-0.01, -0.005, 0.0, 0.0025, 0.005, 0.0075, 0.01, 0.0125, 0.015, 0.02):
        result, parts = evaluation.rollout(straight(env, (beyond, beyond))), evaluation.groups()
        print(f"{beyond * 100:+.2f} cm 멀리: 선 것 {summary(result, parts['선 것'])['lifted']:.3f} · 누운 것 {summary(result, parts['누운 것'])['lifted']:.3f}", flush=True)


class RlPickEvaluation(BaseEvaluation):
    fields = {"lifted": "집음", "missed": "못 집음", "pushed_away": "밀어냄", "time_out": "시간 초과", "pushed": "민 거리 cm", "seconds": "닫기까지 s"}
    headline = ("lifted",)
    main = ["Train/mean_reward", "evaluate/lifted", "evaluate/standing", "evaluate/lying", "evaluate/pushed", "Train/mean_episode_length", "Policy/mean_std", "Perf/total_fps"]
    baselines = {"straight": ("곧게 내려가기", straight), "best": ("가장 나은 상수로 곧게", lambda env: straight(env, env.cfg.baseline.beyond))}
    extras = {"sweep": sweep}

    def begin(self):
        self.pushed, self.seconds = (torch.zeros(self.env.num_envs, device=self.env.device) for _ in range(2))

    def measure(self, alive, going):
        going = going & (self.env.phase == APPROACH)
        self.pushed = torch.where(going, self.env.pushed, self.pushed)
        self.seconds += going * self.env.dt

    def finish(self):
        return {"pushed": self.pushed * 100, "seconds": self.seconds}

    def groups(self):
        lying, kind = self.env.lying.cpu(), self.env.kind.cpu()
        out = {"모두": torch.ones_like(lying), "선 것": ~lying, "누운 것": lying}
        return out | {f"{shape} {'누움' if down else '섬'}": (kind == k) & (lying == down) for k, shape in enumerate(self.env.shapes) for down in (False, True)}

    def curves(self, result):
        parts = self.groups()
        return super().curves(result) | {f"evaluate/{name}": summary(result, parts[part])["lifted"] for name, part in (("standing", "선 것"), ("lying", "누운 것"))}

    def tables(self, results):
        everyone = [["정책", *self.fields.values()], *[[name, *summary(r).values()] for name, r in results.items()]]
        parts = [["물건", *results], *[[part, *[summary(r, mask)["lifted"] for r in results.values()]] for part, mask in self.groups().items()]]
        return [(f"물건 {self.env.num_envs} 개에서 한 판씩", everyone), ("모양마다 집은 비율", parts)]
