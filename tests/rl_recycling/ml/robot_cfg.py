"""학습하는 로봇 (팔 달린 터틀봇) 의 숫자. 두 과제가 같이 쓴다. 모양 · 무게 · 모터는 MJCF (world/out/world.xml) 에 있다."""
import json
from pathlib import Path

from srf_gym.configclass import configclass

# 진짜 로봇에서 잰 값 (srf-twin 의 calibrate 가 쓴 fit.json). 비우면 과제가 손으로 적은 범위 그대로다. 지금은 rl_nav 만 읽는다
NAME = ""          # 어느 로봇인가 (파일의 robot 과 같아야 한다)
CALIBRATION = ""   # fit.json 의 경로
SIGMAS = 2.0       # 흔드는 폭 = 잰 값 ± 이만큼의 sigma
# 배우는 세상 (MJCF) 의 미끄럼 마찰. 닿는 둘 가운데 큰 쪽이 이긴다. 모델과 다르면 시험이 알려 준다
WHEEL_FRICTION, FLOOR_FRICTION = 1.0, 0.3


def calibrated(names, name, path):
    """{이름: [작은 쪽, 큰 쪽]} 과 {이름: 녹화가 가려냈나}. 파일이 없거나, 시뮬이나 다른 로봇의 것이거나, 이름이 빠졌으면 멈춘다.
    못 가려낸 값은 sigma 가 넓게 남아 있으니 그대로 쓴다."""
    found = json.loads(Path(path).read_text(encoding="utf-8"))
    if found["robot"].startswith("truth-"):
        raise ValueError(f"{Path(path).name} 은 진짜 역할을 한 시뮬 ({found['robot']}) 에서 잰 값이다. 배우는 데 쓰지 않는다")
    if found["robot"] != name:
        raise ValueError(f"{Path(path).name} 은 {found['robot']!r} 에서 잰 값이다. 배우는 로봇은 {name!r}")
    if absent := [n for n in names if n not in found["fit"]]:
        raise KeyError(f"{Path(path).name} 에 없는 이름: {', '.join(absent)}")
    fit = {n: found["fit"][n] for n in names}
    return {n: [v["value"] - SIGMAS * v["sigma"], v["value"] + SIGMAS * v["sigma"]] for n, v in fit.items()}, {n: v["seen"] for n, v in fit.items()}

ARM = ("joint1", "joint2", "joint3", "joint4")
GRIPPER = ("gripper_left", "gripper_right")  # 모터 이름. 관절은 뒤에 _joint


@configclass
class WafflePiArmCfg:
    # 바퀴 (opencr · diff_drive_controller)
    wheel_radius = 0.033
    wheel_separation = 0.288
    # 몸: 충돌 모양 전부 (바퀴 · 접은 팔 · 카메라) 를 주행 자세에서 바닥에 비춘 다각형 (base_footprint). 손으로 고치지 않는다: 모델과 다르면 시험이 모델의 값을 알려 준다
    footprint = [[0.0855, -0.015], [0.0855, 0.015], [0.069, 0.133], [0.033, 0.153], [-0.033, 0.153], [-0.197, 0.133], [-0.197, -0.133], [-0.033, -0.153], [0.033, -0.153], [0.069, -0.133]]
    held = [0.167, 0.045]       # 물건을 든 때 앞 끝 x · 반폭 y (주행 자세). 여섯 모양을 집어 들어 잰 가장 큰 값
    # 팔이 명령을 따라가는 법: [속도, 가속]
    servo = [1.0, 4.0]          # arm_servo 의 max_joint_speed · max_joint_accel
    motor = [1.4388, 7.4899]    # open_manipulator_x.hpp 의 kProfileVelocity · kProfileAccel
