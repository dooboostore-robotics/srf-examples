"""rl_reach — 손끝을 말한 자리와 숙인 각으로 보내는 정책 (engine/nodes/rl_reach/rl_reach_controller_node 가 돌린다).

  학습: ./run-training.sh rl_reach  ·  채점: ./run-evaluate.sh rl_reach <model_N.pt | 견줄 상대>
"""
from srf_gym.registry import register

register(
    id="RlReach",
    entry_point=f"{__name__}.env:RlReachEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:RlReachEnvCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agent:RlReachAgentCfg",
        "evaluation_entry_point": f"{__name__}.evaluate:RlReachEvaluation",
    },
)
