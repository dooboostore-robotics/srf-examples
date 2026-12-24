"""학습하는 로봇 (팔 달린 터틀봇) 의 숫자. 두 과제가 같이 쓴다. 모양 · 무게 · 모터는 MJCF (world/out/world.xml) 에 있다."""
from srf_gym.configclass import configclass

ARM = ("joint1", "joint2", "joint3", "joint4")
GRIPPER = ("gripper_left", "gripper_right")  # 모터 이름. 관절은 뒤에 _joint


@configclass
class WafflePiArmCfg:
    # 바퀴 (opencr · diff_drive_controller)
    wheel_radius = 0.033
    wheel_separation = 0.288
    footprint = [-0.197, 0.069, -0.133, 0.133]  # x 앞뒤, y 좌우 (base_footprint)
    # 팔이 명령을 따라가는 법: [속도, 가속]
    servo = [1.0, 4.0]          # arm_servo 의 max_joint_speed · max_joint_accel
    motor = [1.4388, 7.4899]    # open_manipulator_x.hpp 의 kProfileVelocity · kProfileAccel
    lower = [-3.14159, -1.5, -1.5, -1.79]
    upper = [3.14159, 1.5, 1.4, 2.04]
