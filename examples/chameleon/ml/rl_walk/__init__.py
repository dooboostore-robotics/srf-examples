"""rl_walk: the chameleon learns to walk, and to get over what stands in its way.

  learn: ./run-training.sh rl_walk  ·  score: ./run-evaluate.sh rl_walk <model_N.pt | stand>
"""
from srf_gym.registry import register

register(
    id="RlWalk",
    entry_point=f"{__name__}.env:RlWalkEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:RlWalkEnvCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agent:RlWalkAgentCfg",
        "evaluation_entry_point": f"{__name__}.evaluate:RlWalkEvaluation",
    },
)
