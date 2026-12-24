"""rl_nav 설정 — 주행 과제의 숫자는 모두 여기 (로봇은 ../robot_cfg.py, PPO 는 agent.py). 단위는 m · rad · s · kg."""
from robot_cfg import WafflePiArmCfg
from srf_gym.configclass import configclass
from srf_gym.envs.base_env_cfg import BaseEnvCfg, SceneCfg


@configclass
class CommandCfg:
    """어느 장면 (시작 · 목표 · 상자 · 길) 을 어떤 몫으로 줄까 (command.py)."""
    scenes = "scenes_train.txt"  # scene.path 안의 파일
    fixed = False               # 채점: 세상 i 가 늘 장면 i
    blocked_scenes = 0.225      # 상자가 길을 막은 장면의 몫 · 좁은 데서 출발하는 장면의 몫 · 나머지 (채점 장면은 그대로다)
    tight_scenes = 0.225
    tight_start = 0.12          # 출발할 때 몸과 벽 · 상자 사이가 이보다 좁으면 "좁은 데서 출발"


@configclass
class PathCfg:
    spacing = 0.05              # 길을 이 간격으로 고쳐 둔다
    ahead_points = 5
    ahead_step = 0.30


@configclass
class ActionCfg:
    """cmd_vel"""
    linear = [-0.05, 0.26]
    angular = [-1.0, 1.0]


@configclass
class VelocitySmootherCfg:
    """examples/recycling-ws/engine/engine.cpp 와 같은 값"""
    max_linear_accel = 0.5
    max_angular_accel = 2.0


@configclass
class CollisionMonitorCfg:
    stop = [0.13, 0.14]         # 앞 x, 좌우 y
    slow = [0.27, 0.17]
    slowdown_ratio = 0.6
    min_points = 4
    max_observation_range = 1.5
    reverse_escape_ratio = 0.3
    rotation_clearance = 0.22
    rotation_escape_ratio = 1.0
    turn = []                   # 도는 쪽마다 다른 정지 다각형 (srf-nav velocity_polygon 의 하위 다각형들, 같은 이름의 값). [] = 끔 (지금 앱과 같다)


@configclass
class ScanCfg:
    """LDS-03"""
    range_min = 0.12
    range_max = 3.5
    blocked_deg = [135, 204]    # 몸 뒤 구조물에 가려 빈다
    blocked_ratio = 0.8         # 가려진 판의 비율. 늘 비면 정규화가 그 칸을 100 배로 키워, 한 번이라도 보이면 정책이 튄다
    sigma = 0.01
    dropout = 0.006


@configclass
class GoalCfg:
    xy_tolerance = 0.20
    yaw_tolerance = 0.35


@configclass
class RandomizeCfg:
    """[작은 쪽, 큰 쪽]. srf-twin 이 잰 불확실도가 나오면 바꾼다"""
    delay_ticks = [0, 10]       # 0–100 ms
    wheel_friction = [0.7, 1.3]  # 곱
    wheel_gain = [0.8, 1.2]     # 곱
    body_mass = [0.9, 1.1]      # 곱
    load = [0.02, 0.30]         # 들었을 때 손의 무게
    load_ratio = 0.5            # 들고 시작하는 비율
    pose_sigma = [0.02, 0.02]   # 위치 추정 오차 (m, rad), 한 판 동안 그대로


@configclass
class RewardsCfg:
    """항마다의 무게 (reward.py)."""
    progress = 10.0             # 길 따라 나아간 거리 1 m 마다
    off_path = -1.0             # 길에서 1 m 떨어져 1 s
    near = -1.0                 # 몸이 벽 · 상자에 near_distance 안으로 1 s
    near_distance = 0.05
    contact = -20.0
    action_change = -0.05       # (범위의 반을 1 로 본 변화)²
    arrive = 20.0


@configclass
class RlNavEnvCfg(BaseEnvCfg):
    policy_task = "nav"
    decimation = 50             # 10 Hz
    ticks = 10                  # 100 Hz: velocity_smoother · collision_monitor
    episode_length_s = 30.0
    scene = SceneCfg(num_envs=1024, contacts=48, constraints=120)
    eval_num_envs = 500         # 고르기 장면 (씨 1000–1499) 하나에 세상 하나
    sample_every = 35
    robot = WafflePiArmCfg()

    command = CommandCfg()
    path = PathCfg()
    action = ActionCfg()
    velocity_smoother = VelocitySmootherCfg()
    collision_monitor = CollisionMonitorCfg()
    scan = ScanCfg()
    goal = GoalCfg()
    randomize = RandomizeCfg()
    rewards = RewardsCfg()

    def play(self):
        cfg = super().play()
        cfg.command.scenes, cfg.command.fixed = "scenes_eval.txt", True
        return cfg
