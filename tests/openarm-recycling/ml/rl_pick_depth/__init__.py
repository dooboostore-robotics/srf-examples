"""rl_pick_depth — rl_pick 의 student: 정답 대신 준 좌표와 손목 카메라의 뎁스를 본다. teacher (rl_pick) 를 따라 한다 (DAgger: student 가 몰고, 그 자리에서 teacher 가 할 것을 배운다).

  학습: python -m srf_gym.train rl_pick_depth --checkpoint <rl_pick 의 model_N.pt>
"""
from srf_gym.registry import register

register(
    id="RlPickDepth",
    entry_point=f"{__name__}.env:RlPickDepthEnv",
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:RlPickDepthEnvCfg",
        "rsl_rl_cfg_entry_point": f"{__name__}.agent:RlPickDepthAgentCfg",
        "evaluation_entry_point": "rl_pick.evaluate:RlPickEvaluation",
    },
)
