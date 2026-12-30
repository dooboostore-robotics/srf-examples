"""rl_pick 설정 — 집기의 숫자는 모두 여기. 단위는 m · rad · s · kg. 자리는 로봇 몸 (openarm_body_link0) 의 좌표: x 앞 · y 왼쪽 · z 위. 배우는 것은 늘 왼팔이다."""
from srf_gym.configclass import configclass
from srf_gym.envs.base_env_cfg import BaseEnvCfg, SceneCfg


@configclass
class ArmCfg:
    """벨트 줄과 같은 값: examples/openarm 의 arms.yaml · openarm_v1.yaml, engine/planning/arm_model"""
    margin = 0.1                # 관절 한계에서 비워 두는 만큼
    wrist = 0.23                # 여섯째 관절이 제 팔에 닿는 쪽 (왼팔은 +) 끝에서 비우는 만큼
    finger_open = 0.044
    finger_speed = 0.085        # m/s (ArmClient::grip)
    motor = [2.0, 20.0]         # 시뮬 모터의 프로파일: 빠르기 · 가속


@configclass
class CommandCfg:
    """어디를 집으라고 하나 (command.py). 물건은 when 초 뒤에 이 자리를 지난다."""
    along = [0.10, 0.58]        # y: 팔이 닿는 데 (벨트를 따라). 끝은 팔이 겨우 닿는다
    across = [0.12, 0.48]       # x: 벨트의 폭 (가운데가 0.30). 벨트보다 넓게 뽑아 난간에 붙은 것이 많다
    when = [1.5, 3.0]
    speed = 0.10                # m/s: 벨트 줄의 빠르기
    other_speeds = [0.0, 0.15]  # 이 사이도 섞는다
    others = 0.4                # 섞는 몫 (그 가운데 넷에 하나는 서 있다)
    both_ways = True            # 벨트가 가는 쪽: 로봇과 팔에 따라 +y · −y 가 다 나온다


@configclass
class ItemCfg:
    """벨트 줄에 나오는 물건 (world/out/items.txt). kinds · variants 를 적으면 그것만"""
    table = "items.txt"         # 채점만: new_items.txt (world/new_items.py) 는 배울 때 안 나온 물건
    scans = "scan"              # 스캔한 진짜 물건의 폴더 (scan.py). world/out/scan
    scan_split = "train"        # train | new (채점만)
    scan_share = 0.0            # 그 물건의 몫. 0 이면 싣지 않는다
    scan_weak = []              # 스캔한 것 가운데 이 이름들은 세 배로 나온다
    kinds = []
    variants = []
    widest = 0.080              # m: 손가락은 0.088 까지 가지만 끝의 턱 사이는 0.0826 이다. 0.083 부터는 쥐어도 놓지 못한다 (0 %), 0.080 까지는 놓는다 (99 % 넘게)
    thinnest = 0.006            # m: 이보다 납작한 것은 위에서 못 쥔다
    beside = 0.35               # 바로 옆에 다른 물건이 같이 흘러오는 몫. 보여 주지 않는다: 무엇을 고를지는 이 정책의 일이 아니다
    gap = [0.005, 0.06]         # m: 그 틈
    standing = 0.4              # 세워진 몫
    friction = [0.7, 1.1]       # 손가락과의 마찰 (벨트 줄은 0.9: 손가락의 값이 이긴다)
    grip_stiffness = 30000.0


@configclass
class ActionCfg:
    """로봇에 걸린 한계와 같다: 폰 텔레옵과 규칙 집기의 가속, 장치의 빠르기와 앞서는 만큼. 보내는 법은 ArmGoals.step (폰과 같은 길)"""
    limit = [1.0, 2.0]          # rad/s: 제어기의 빠르기 한계. 판마다 이 사이에서 뽑고 정책이 본다. 1.0 은 진짜 팔, 2.0 은 시뮬
    acceleration = [3.0, 10.0]  # rad/s²: 그 양 끝에서 목표의 빠르기가 바뀌는 만큼
    speed = 0.9                 # 목표가 가는 가장 큰 빠르기: 한계의 이만큼
    max_lead = 0.3              # 목표는 잰 관절에서 이보다 멀어지지 않는다 (무게에 0.2 rad 까지 처진다)
    goal_speed = 0.85           # 한계의 이만큼: 제어기는 잰 자리에서 목표까지를 이 빠르기로 잰 시간에 걸쳐 곧게 간다
    delay = [3, 13]             # 목표를 보내고 제어기가 그리로 떠날 때까지 (10 ms 의 수). 벨트 줄에서 목표와 시킨 자리의 늦음 (가운데 값 205 ms) 이 같게 맞췄다
    gain = [0.9, 1.1]           # 모터의 단단함이 다른 만큼


@configclass
class CarryCfg:
    """든 뒤: 정책은 쉬고, 규칙 집기가 통으로 갈 때처럼 흔든다. 끝까지 쥐고 있어야 성공"""
    seconds = 1.5
    turn = 0.5                  # s: 처음 이만큼은 아무 데로나, 그다음 통 위로 (멈췄다 돌아가는 흔들림)
    swing = 0.4                 # rad
    speed = 0.8                 # 한계의 이만큼. 가속은 ActionCfg 의 것
    bins = [                    # 규칙 집기가 통 위에서 놓은 자세들 (왼팔로 고친 것)
        [-1.77, -2.41, 1.10, 0.11, 1.30, -0.14, -1.13], [-1.62, -2.25, -1.47, 1.36, -1.45, 0.49, -1.23],
        [-1.73, -3.16, 1.36, 0.27, 1.27, 0.08, -1.49], [-1.80, -2.48, 1.47, 0.66, 1.25, -0.51, -1.16],
        [-1.66, -2.14, 1.46, 0.26, 1.46, -0.64, -1.29], [-1.62, -2.77, -1.47, 0.46, -1.43, -0.59, -1.28],
        [-1.88, -2.34, 1.49, 0.37, 0.67, -0.64, -0.71], [-2.05, -2.53, -0.54, 0.38, -1.34, -0.26, -1.29]]


@configclass
class NearCfg:
    """물건이 벌린 손가락 사이나 바로 아래에 있는 시작 (pregrasp.py)"""
    share = 0.45                # 옆에 다른 물건이 없고 맞는 자세가 있는 판에서 이만큼
    oblong = 0.8                # 긴 상자는 더 많이, 손을 많이 돌린 자세에서만. 합쳐 모두의 30 % 쯤이 된다
    above = 0.10                # m: 반은 이만큼까지 위에서
    down = 0.95                 # 손이 아래를 보는 만큼
    turn = 1.5                  # rad: 기다리는 자세에서 관절마다 이 안
    poses = 400000


@configclass
class StartCfg:
    near = NearCfg()
    pose = [0.365, -2.053, -0.972, 1.396, 1.299, -0.226, -1.471]  # 기다리는 자세
    ready = []                  # 벨트가 이 팔 쪽에서 올 때 (−y 로 갈 때) 의 기다리는 자세들 (왼팔로 고친 것): 있으면 그런 판의 반은 이 가운데 하나에서 시작한다
    spread = 0.15               # 관절마다 ±
    turned = 0.4                # 손목 (일곱째 관절) 이 아무 데로나 돌아간 채 시작하는 몫: 돌려 쥐는 것이 나은 네모난 물건을 겪게


@configclass
class RewardsCfg:
    """항마다의 무게 (reward.py). progress 는 '얼마나 왔나' 의 변화라 되돌아가면 그만큼 잃는다."""
    progress = 1.0
    picked = 5.0                # 쥐고 들었다
    deep = 5.0                  # 그때 물건이 손끝에서 얼마나 안쪽인가 (0 – 1)
    lifted = 15.0               # 흔들어도 안 놓쳤다
    early = 0.0                 # 다 들었을 때 남은 시간의 몫 (0 – 1) 만큼 더
    dropped = -5.0              # 흔들다 놓쳤다
    idle = -1.0                 # 1 s 마다
    bump = -2.0                 # 손가락 아닌 곳이 닿은 채 1 s
    scrape = -1.0               # 손가락이 벨트 · 난간에 닿은 채 1 s
    hit = -1.0                  # 벨트 · 난간을 100 N 으로 누를 때마다 (한 걸음)
    outside = -20.0             # 제 자리 밖으로 1 m 나간 채 1 s
    lost = -3.0                 # 물건이 벨트를 벗어났다
    action_change = -0.002


@configclass
class RlPickEnvCfg(BaseEnvCfg):
    policy_task = "pick"
    decimation = 10             # 행동 50 Hz
    ticks = 2                   # 제어기 100 Hz
    episode_length_s = 8.0
    scene = SceneCfg(num_envs=4096, contacts=64, constraints=320)
    eval_num_envs = 1024
    sample_every = 10
    robot = ArmCfg()

    command = CommandCfg()
    item = ItemCfg()
    action = ActionCfg()
    carry = CarryCfg()
    start = StartCfg()
    rewards = RewardsCfg()
    lift = 0.10                 # 이만큼 올라가
    hold_s = [0.3, 0.9]         # 이 사이의 어느 동안 쥐고 있으면 든 것: 그때부터 흔든다. 로봇은 손만 보고 넘겨받아 때가 조금씩 다르다
    side = [0.10, 0.62]         # m: 손끝이 다녀도 되는 y. 안쪽은 다른 팔의 자리다
    shallowest = -0.005         # m: 손끝에서 물건의 축까지 이보다 안쪽이어야 쥔 것
    crooked = 0.3               # 닫는 방향이 물건의 폭과 어긋난 만큼 (0 – 1). 이보다 작아야 쥔 것
    deep = 0.012                # m: 두 손가락 끝에서 물건의 축까지 이만큼 더 안쪽을 노린다

    def play(self):
        """채점은 로봇이 늘 하는 시작에서만: 돌아간 손목도, 가까운 시작도 없이"""
        cfg = super().play()
        cfg.start.turned = cfg.start.near.share = 0.0
        return cfg
