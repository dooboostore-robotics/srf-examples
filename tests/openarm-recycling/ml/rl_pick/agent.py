"""RlPick 학습자 설정 (공통 PPO 값은 srf_gym/agents/base_agent.py). 행동 분포는 Beta [-1, 1]: 한계 안에서만 뽑는다."""
from srf_gym.agents.base_agent import ActorCfg, BaseAgentCfg, CriticCfg, PPOCfg
from srf_gym.configclass import configclass


@configclass
class RlPickAgentCfg(BaseAgentCfg):
    num_steps_per_env = 32
    max_iterations = 3000
    save_interval = 100
    obs_groups = {"actor": ["policy"], "critic": ["policy"]}  # teacher: 정답을 다 본다
    actor = ActorCfg(hidden_dims=[512, 256, 128], obs_normalization=True, distribution_cfg={"class_name": "BetaDistribution", "action_range": [-1.0, 1.0]})
    critic = CriticCfg(hidden_dims=[512, 256, 128], obs_normalization=True)
    algorithm = PPOCfg(learning_rate=0.0005, entropy_coef=0.002)
