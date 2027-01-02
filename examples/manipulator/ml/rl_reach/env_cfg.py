"""rl_reach 설정 — 손끝 보내기 과제의 숫자는 모두 여기. 단위는 m · rad · s."""
from srf_gym.configclass import configclass
from srf_gym.envs.base_env_cfg import BaseEnvCfg, SceneCfg


@configclass
class ArmCfg:
    motor = [1.4388, 7.4901]    # configs/simulator/robots/arm.yaml 의 profile_speed · profile_acceleration


@configclass
class CommandCfg:
    """목표와 처음 자세는 관절을 이 안에서 뽑아 정한다: 늘 닿는 곳이다"""
    joints_low = [-1.57, -1.1, -0.6, -0.6]
    joints_high = [1.57, 0.6, 1.0, 1.5]
    min_z = 0.05                # 손끝의 높이 (base_link)
    min_reach = 0.10            # 밑동 축에서 손끝까지
    period = 3.0                # 이만큼마다 목표가 바뀐다 (한 판에 두 번)


@configclass
class ActionCfg:
    speed = 1.2                 # 관절 속도의 한계 (rad/s). 얌전한 정책은 작게: env.action.speed=0.5
    max_lead = 0.2              # 관절 목표는 잰 관절에서 이보다 멀어지지 않는다 (제어기의 max_lead)
    min_tip_z = 0.02            # 손끝이 이 아래로 더 가는 목표는 버린다 (제어기의 min_tip_z)


@configclass
class RewardsCfg:
    """항마다의 무게 (reward.py)."""
    distance = -4.0             # 1 m 떨어진 채 1 s
    near = 2.0                  # 딱 맞은 채 1 s (2 cm 에서 0.37 배)
    pitch = -0.5                # 1 rad 틀린 채 1 s
    level = 1.0                 # 각까지 맞은 채 1 s (0.1 rad 에서 0.37 배)
    touch = -5.0                # 작업대에 닿은 채 1 s
    action_change = -0.01


@configclass
class RlReachEnvCfg(BaseEnvCfg):
    policy_task = "reach"
    device = "cpu"              # GPU 가 있으면 env.device=cuda:0 --num_envs 4096
    decimation = 20             # 25 Hz
    ticks = 4                   # 100 Hz: 제어기의 한 틱
    episode_length_s = 6.0
    scene = SceneCfg(num_envs=256, contacts=24, constraints=100)
    eval_num_envs = 256
    sample_every = 8
    robot = ArmCfg()

    command = CommandCfg()
    action = ActionCfg()
    rewards = RewardsCfg()
