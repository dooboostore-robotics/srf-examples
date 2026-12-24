"""rl_pick 설정 — 집기 과제의 숫자는 모두 여기 (로봇은 ../robot_cfg.py, PPO 는 agent.py). 단위는 m · rad · s · kg."""
from robot_cfg import WafflePiArmCfg
from srf_gym.configclass import configclass
from srf_gym.envs.base_env_cfg import BaseEnvCfg, SceneCfg


@configclass
class CommandCfg:
    """어떤 물건이 어디 있다고 미션이 알려 주나 (command.py)."""
    fixed = False               # 채점: 세상 i 의 물건 모양 · 서고 누움이 늘 같다 (고르게 나온다)
    spread = [0.02, 0.03]       # 본 자리: mission.pick_x 둘레 앞뒤 ± · 좌우 ±
    lying_ratio = 0.5


@configclass
class ActionCfg:
    joint_delta = 0.05          # 한 걸음에 관절 목표를 옮기는 가장 큰 양
    max_lead = 0.20             # 관절 목표는 잰 관절에서 이보다 멀어지지 않는다
    approach_s = 6.0            # 이 안에 "닫아라" 가 안 나오면 끊는다
    min_tip_z = 0.005           # 손끝 (base_footprint) 이 이보다 내려가는 목표는 안 보낸다


@configclass
class MissionCfg:
    """examples/recycling-ws 의 configs/policy/mission/default.yaml · grasp.hpp 와 같은 값"""
    pick_x = 0.22               # 물건 가운데까지 (base_link)
    pre_grasp = 0.08
    grip_open = 0.0175
    grip_closed = -0.010
    wrist_standing = 88.0       # deg
    wrist_lying = 60.0
    standing_grip_below = 0.04
    standing_max_z = 0.12
    lying_z = [0.008, 0.03]
    descend_speed = 0.08        # 곧게 내려가기 · 들기 (손끝, m/s)
    close_s = 0.8
    carry = [0.0, -0.7636, -0.0893, 1.3569]  # 주행 자세 (configs/poses/manipulator.json 의 cruise)
    carry_s = 2.0


@configclass
class ErrorPartCfg:
    """본 자리 − 참 자리: [앞뒤 (팔 → 물건 방향), 좌우]"""
    bias = [0.0, 0.0]
    sigma = [0.01, 0.01]


@configclass
class ErrorCfg:
    """내려가기 시작할 때 본 자리만 안다. 임시: 미션에서 잰 분포로 바꾼다"""
    standing = ErrorPartCfg()
    lying = ErrorPartCfg()


@configclass
class BaselineCfg:
    beyond = [0.0075, 0.0]      # 가장 나은 상수로 곧게: 쥘 자리를 이만큼 멀리 (선 것, 누운 것). run-evaluate.sh rl_pick sweep 으로 고른다


@configclass
class RandomizeCfg:
    """[작은 쪽, 큰 쪽]"""
    friction = [0.8, 1.2]       # 손가락 · 물건 마찰의 곱
    gripper_delay = [0, 5]      # 닫기가 늦는 걸음 (0.05 s)
    lying_off_deg = 25.0        # 누운 긴 축과 손의 방향이 어긋난 각 ± (max_axis_off_deg)


@configclass
class RewardsCfg:
    """항마다의 무게 (reward.py)."""
    closer = 5.0                # 손끝이 참 쥘 자리에 1 m 가까워질 때마다
    lifted = 20.0               # 닫고 들어서 물건이 5 cm 넘게 올라갔다
    pushed = -5.0               # 닫기 전에 물건을 1 m 밀 때마다
    touch = -1.0                # 손가락 아닌 곳이 물건 · 바닥에 닿은 채 1 s, 손가락이 바닥에 닿은 채 1 s
    action_change = -0.01


@configclass
class RlPickEnvCfg(BaseEnvCfg):
    policy_task = "pick"
    decimation = 25             # 20 Hz
    ticks = 5                   # 100 Hz: arm_servo · 모터 프로파일
    episode_length_s = 12.0     # 내려가기 6 + 닫고 들고 접기
    scene = SceneCfg(num_envs=1024, contacts=32, constraints=120)
    eval_num_envs = 600         # 물건 여섯 모양 × 서고 누움 × 50
    sample_every = 4
    robot = WafflePiArmCfg()

    command = CommandCfg()
    action = ActionCfg()
    mission = MissionCfg()
    error = ErrorCfg()
    baseline = BaselineCfg()
    randomize = RandomizeCfg()
    rewards = RewardsCfg()

    def play(self):
        cfg = super().play()
        cfg.command.fixed = True
        return cfg
