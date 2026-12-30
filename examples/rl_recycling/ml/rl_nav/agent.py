"""RlNav 학습자 설정 (공통 PPO 값은 srf_gym/agents/base_agent.py).

행동 분포는 Beta [-1, 1]: 한계 안에서만 뽑는다. Gaussian 은 잘린 바깥으로 평균과 std 가 끝없이 커졌다 (주행 2,000 iteration 에 출력 26, 99 % 가 잘림).
"""
from srf_gym.agents.base_agent import ActorCfg, BaseAgentCfg, CriticCfg, PPOCfg
from srf_gym.configclass import configclass


@configclass
class RlNavAgentCfg(BaseAgentCfg):
    num_steps_per_env = 24
    max_iterations = 611        # 1,500 만 걸음 (1,024 세상)
    save_interval = 100
    actor = ActorCfg(hidden_dims=[256, 128, 64], obs_normalization=True, distribution_cfg={"class_name": "BetaDistribution", "action_range": [-1.0, 1.0]})
    critic = CriticCfg(hidden_dims=[256, 128, 64], obs_normalization=True)
    algorithm = PPOCfg(learning_rate=0.001, entropy_coef=0.0)
