"""rl_pick — 준 좌표로 가서 쥐고 드는 정책 하나 (네 팔이 같이 쓴다: 왼팔의 꼴로 배우고 오른팔은 거울로).

  학습: ./run-training.sh rl_pick  ·  채점: ./run-evaluate.sh rl_pick <model_N.pt>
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
