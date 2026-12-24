"""rl_pick — 손이 물건 위에 온 때부터 닫을 자리에 설 때까지의 집기 정책 (arm_servo 의 관절 목표 자리).

  학습: ./run-training.sh rl_pick  ·  채점: ./run-evaluate.sh rl_pick <model_N.pt | 견줄 상대>
"""
from srf_gym.registry import register

register(
    id="RlPick",
    entry_point=f"{__name__}.env:RlPickEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:RlPickEnvCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agent:RlPickAgentCfg",
        "evaluation_entry_point": f"{__name__}.evaluate:RlPickEvaluation",
    },
)
