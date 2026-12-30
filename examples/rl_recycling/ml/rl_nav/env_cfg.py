"""rl_nav 설정 — 주행 과제의 숫자는 모두 여기 (로봇은 ../robot_cfg.py, PPO 는 agent.py). 단위는 m · rad · s · kg."""
from pathlib import Path

from robot_cfg import CALIBRATION, FLOOR_FRICTION, NAME, WHEEL_FRICTION, WafflePiArmCfg, calibrated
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
class ReplanCfg:
    """길을 앱처럼 다시 낸다 (planner.py). 앱의 global_costmap · planner_server · bt_navigator 와 같은 이름 · 같은 값"""
    enabled = False             # 끔 = 길은 지도만 보고 낸 것 하나로 끝까지. 켬 = 라이다가 본 상자에 막히면 돌아가는 길로, 길이 없으면 선다
    replanning_period = 1.0     # 막혔는지 보는 주기 · 길이 없을 때 다시 묻는 주기
    obstacle_max_range = 2.5
    raytrace_max_range = 3.0
    inflation_radius = 0.25
    cost_scaling_factor = 3.0
    tolerance = 0.5
    max_points = 200            # 길 하나의 점 (spacing 마다)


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
    stop = [0.1455, 0.163]      # 앞 x, 좌우 y: 몸 앞 6 cm · 옆 1 cm (앱과 같은 규칙, 시험이 몸과 견준다). 물건을 든 판은 두 앞 x 가 든 몸만큼 길다
    slow = [0.2855, 0.193]      # 몸 앞 20 cm · 옆 4 cm
    slowdown_ratio = 0.6
    min_points = 4
    max_observation_range = 1.5
    reverse_escape_ratio = 0.3
    rotation_clearance = 0.248  # 제자리 회전을 허락하는 둘레: 몸에서 가장 먼 꼭짓점 (뒤 모서리 0.238) + 1 cm. 뒤 135–204° 는 라이다가 못 본다
    rotation_escape_ratio = 1.0
    turn = []                   # 도는 쪽마다 다른 정지 다각형 (srf-nav velocity_polygon 의 하위 다각형들, 같은 이름의 값). [] = 끔 (지금 앱과 같다)


@configclass
class ScanCfg:
    """LDS-03"""
    range_min = 0.12
    range_max = 3.5
    blocked_deg = [135, 204]    # 몸 뒤 구조물에 가려 빈다
    blocked_ratio = 0.8         # 가려진 판의 비율. 늘 비면 정규화가 그 칸을 100 배로 키워, 한 번이라도 보이면 정책이 튄다
    sigma = 0.01                # 실측 2.9 mm · 미션 시뮬 3 mm 보다 세 배 넓게 흔든다. 설계 때의 시작값이고, 좁힌 것과 견줘 보지 않았다
    dropout = 0.006


@configclass
class GoalCfg:
    xy_tolerance = 0.20
    yaw_tolerance = 0.35


@configclass
class RandomizeCfg:
    """[작은 쪽, 큰 쪽]. 잰 값이 있으면 measured() 가 바퀴 비 · 바퀴 마찰 · 몸무게를 바꾼다"""
    source = "재지 않은 폭 (손으로 적은 범위)"
    delay_ticks = [0, 20]       # 0–200 ms: 정책이 로봇에서 돌든 PC 에서 돌든 품는다 (PC 에서 명령이 바퀴에 닿기까지 잰 값 67–173 ms)
    wheel_friction = [0.7, 1.3]  # 곱
    wheel_gain = [0.8, 1.2]     # 곱
    body_mass = [0.9, 1.1]      # 곱
    load = [0.02, 0.30]         # 들었을 때 손의 무게
    load_ratio = 0.5            # 들고 있는 판의 비율 (든 장면은 몸도 길도 그만큼 길다). 채점은 장면에 적힌 대로
    pose_sigma = [0.02, 0.02]   # 위치 추정 오차 (m, rad), 한 판 동안 그대로
    wheel_ratio = []            # 바퀴 목표 속도에 곱, [왼쪽, 오른쪽] 의 범위. 난수 하나로 같이 흔든다 (녹화가 아는 것은 둘의 비다). 잰 값이 있을 때만 쓴다


def measured(name, path):
    """잰 값 (robot_cfg.py 의 NAME · CALIBRATION) 으로 고친 흔들기. 경로가 비었으면 손으로 적은 범위 그대로. 지연은 이 파일로 좁히지 않는다 (무선 왕복이 안 들었다)."""
    cfg = RandomizeCfg()
    if not path:
        return cfg
    names = ("wheel_left_ratio", "wheel_right_ratio", "floor_friction", "base_mass")
    ranges, seen = calibrated(names, name, path)
    left, right, friction, mass = ranges.values()
    if friction[0] < FLOOR_FRICTION:
        raise ValueError(f"floor_friction {friction}: 배우는 세상의 바닥 마찰 {FLOOR_FRICTION} 보다 작게는 못 흔든다 (큰 쪽이 이긴다)")
    cfg.wheel_ratio, cfg.wheel_friction, cfg.body_mass = [left, right], [f / WHEEL_FRICTION for f in friction], mass
    cfg.source = f"{name}, {Path(path).name}: {' · '.join(n if seen[n] else n + ' (못 가려냄)' for n in names)}"
    return cfg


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
    replan = ReplanCfg()
    action = ActionCfg()
    velocity_smoother = VelocitySmootherCfg()
    collision_monitor = CollisionMonitorCfg()
    scan = ScanCfg()
    goal = GoalCfg()
    randomize = measured(NAME, CALIBRATION)
    rewards = RewardsCfg()

    def play(self):
        cfg = super().play()
        cfg.command.scenes, cfg.command.fixed = "scenes_eval.txt", True
        return cfg
