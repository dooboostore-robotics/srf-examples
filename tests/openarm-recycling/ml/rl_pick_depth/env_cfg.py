"""rl_pick_depth 설정: rl_pick 의 것에 손목 카메라와 준 좌표의 어긋남을 더한다"""
from srf_gym.configclass import configclass
from srf_gym.envs.base_env_cfg import SceneCfg

from rl_pick.env_cfg import RlPickEnvCfg, StartCfg


@configclass
class EyeCfg:
    """손목의 D405 (configs/line.yaml 의 left_wrist 640×360) 를 줄인 것. 자리와 각도는 로봇이 만들어진 그대로"""
    width = 48
    height = 27
    focal = 325 / 640           # 가로에 대한 비
    near = 0.07                 # m: 이보다 가까운 것은 안 보인다 (빈 곳)
    far = 0.6                   # m: 이보다 먼 것은 이 값
    side = -0.018               # m: 오른팔의 카메라는 손의 가운데에서 다른 쪽으로 비켜 있다. 거울로 보면 여기다
    shift = 0.002               # m: 붙인 자리의 어긋남 ±
    every = 2                   # 걸음: 25 Hz
    noise = 0.01                # 거리의 이만큼 흔들린다 (1 시그마)
    holes = 0.02                # 아무 데나 빈 곳
    edge = 0.5                  # 깊이가 뚝 끊기는 가장자리가 비는 몫
    step = 0.02                 # m: 이만큼 다르면 가장자리
    clear = 0.3                 # 투명하거나 반짝여 잘 안 보이는 물건의 몫
    clear_holes = [0.3, 0.95]   # 그 물건에서 비는 몫
    blind = False               # 채점만: 뎁스를 가린다


@configclass
class RlPickDepthEnvCfg(RlPickEnvCfg):
    scene = SceneCfg(path="../rl_pick/world/out", num_envs=4096, contacts=96, constraints=400)
    eye = EyeCfg()
    start = StartCfg(ready=[    # 손끝이 벨트 위 33 cm, 손목 카메라가 오는 쪽의 벨트를 본다 (벨트 줄의 길목 자세와 같은 값)
        [0.183, -2.808, 0.235, 1.100, 0.050, -0.685, -1.401], [0.167, -2.942, 0.295, 1.192, -0.120, -0.685, -1.349]])
    place_error = [0.025, 0.025, 0.015]  # m: 준 좌표가 어긋난 만큼 ± (x · y · z), 한 판 내내 같다
