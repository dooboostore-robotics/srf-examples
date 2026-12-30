"""RlPickDepth 학습자 설정 (srf_gym/agents/distillation_agent.py)"""
from srf_gym.agents.base_agent import CnnActorCfg
from srf_gym.agents.distillation_agent import DistillationAgentCfg, DistillationCfg
from srf_gym.configclass import configclass

from rl_pick.agent import RlPickAgentCfg


@configclass
class RlPickDepthAgentCfg(DistillationAgentCfg):
    num_steps_per_env = 16
    max_iterations = 6000
    save_interval = 250
    obs_groups = {"student": ["policy", "depth"], "teacher": ["teacher"]}
    student = CnnActorCfg(hidden_dims=[512, 256, 128], obs_normalization=True, distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.1},
                          cnn_cfg={"output_channels": [16, 32, 64], "kernel_size": [5, 3, 3], "stride": [2, 2, 2], "activation": "elu"})
    teacher = RlPickAgentCfg().actor  # 배운 그대로
    algorithm = DistillationCfg(learning_rate=0.0005)
