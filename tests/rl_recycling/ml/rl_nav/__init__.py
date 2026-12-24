"""rl_nav — 계획기가 낸 길을 따라 목표까지 가는 주행 정책 (nav2 controller 자리).

  학습: ./run-training.sh rl_nav  ·  채점: ./run-evaluate.sh rl_nav <model_N.pt | 견줄 상대>
"""
from srf_gym.registry import register

register(
    id="RlNav",
    entry_point=f"{__name__}.env:RlNavEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:RlNavEnvCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agent:RlNavAgentCfg",
        "evaluation_entry_point": f"{__name__}.evaluate:RlNavEvaluation",
    },
)
