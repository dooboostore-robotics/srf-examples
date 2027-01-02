"""How RlWalk learns (the common PPO values are in srf_gym/agents/base_agent.py). Beta [-1, 1]: it never asks for more than the joints may."""
from srf_gym.agents.base_agent import ActorCfg, BaseAgentCfg, CriticCfg, PPOCfg
from srf_gym.configclass import configclass


@configclass
class RlWalkAgentCfg(BaseAgentCfg):
    num_steps_per_env = 24
    max_iterations = 3000
    save_interval = 100
    actor = ActorCfg(hidden_dims=[512, 256, 128], obs_normalization=True, distribution_cfg={"class_name": "BetaDistribution", "action_range": [-1.0, 1.0]})
    critic = CriticCfg(hidden_dims=[512, 256, 128], obs_normalization=True)
    algorithm = PPOCfg(learning_rate=0.001, entropy_coef=0.0)
