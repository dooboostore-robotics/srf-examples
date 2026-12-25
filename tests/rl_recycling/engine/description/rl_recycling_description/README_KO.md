[English](README.md) · 한국어

# rl_recycling_description

rl_recycling 로봇의 몸 모델이다. ROBOTIS TurtleBot3 Waffle Pi + OpenMANIPULATOR-X 에 이 로봇만의 부품 둘, **손목 RealSense D435** 와 **차체 앞에 뒤집어 단 파이카메라 받침** 을 더했다.
엔진 · 시뮬레이터 · viz 가 **같은 몸 정보 (관절 · 링크 · 카메라 자세 · 충돌 모양)** 를 쓰므로 TF, 팔 계획, 카메라 투영이 진짜 로봇과 시뮬레이터에서 같다.

## 어디서 왔나

`urdf/turtlebot3_manipulation.urdf` 는 srf-simulator 가 주는 로봇
`libs/srf-simulator/data/robots/robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf` (TurtleBot3 Waffle Pi + OpenMANIPULATOR-X, RealSense 없음) 을 **일부러 복사** 해 이 로봇에 맞게 고친 것이다. 파일 맨 위 주석에 바꾼 것이 적혀 있다.

- 파이카메라: 원래 받침을 뒤집어 셋째 층 앞에 매달았고 똑바로 앞을 본다 (`pi_mount_joint` · `pi_camera_bracket`). 차체 메시는 `base_project3.stl` (원래 차체에서 파이카메라 받침을 뺀 것)
- 손목 D435 는 `link5` 에 3D 프린트한 받침으로 달렸다 (`wrist_bracket` · `camera_*`). `link5` 메시는 `project3_link5.stl`
- 팔 관절 한계: joint1~3 ±π (접은 자세의 joint2 −118.9° 와 joint3 87.5° 는 ROBOTIS 한계 밖이다), joint4 −1.79 ~ 2.04 로 그리퍼가 아래팔에 부딪히지 않게 한다 (엔진의 `engine/nodes/mission/mission_policy.hpp`)
- 라이다: `base_scan` 은 원래의 LDS-01 원통이 아니라 이 로봇의 상자 모양 LDS 다
- `ros2_control` 블록 (Isaac / 진짜 하드웨어 인터페이스)

이 폴더는 혼자 선다. 기본 부품 (바퀴, 팔 링크, 그리퍼) 도 복사본이고 (dooboostore-robotics/srf-simulator 커밋 `c848316`), 모든 `package://` 는 `configs/app.yaml` 의 한 줄 (`packages`) 인 `rl_recycling_description` 을 가리킨다.
srf-simulator 의 로봇이 바뀌면 이 사본과 견주어 손으로 옮겨야 한다. 이 파일을 저절로 다시 만드는 것은 없다.

시뮬레이터 로봇은 `rl_recycling::sim::WafflePiArm` (`simulator/robot/`) 이다. `srf_simulator::robots::robotis::TurtleBot3Manipulation` 을 상속하고 이 URDF 와 SRDF 를 넘긴다.

## 누가 쓰나

| 파일 | 쓰는 곳 |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` | 엔진 `robot_state_publisher` (TF); 시뮬레이터의 로봇 몸 (MuJoCo) · 카메라 그리기 · 데이터 도구; viz (`robot_state_publisher` 가 내는 `robot_description` + 메시로 로봇을 그린다). 경로는 빌드할 때 `RL_RECYCLING_URDF_PATH` 로 박히고, 진짜 로봇에서는 `--urdf` 로 바꿀 수 있다 |
| `srdf/turtlebot3_manipulation.srdf` | 시뮬레이터 팔의 제 몸 충돌 검사 (`srf_simulator::robots::ArmCollision`): 건너뛸 링크 쌍의 표. 받은 SRDF 의 사본에 이 로봇만의 부품 쌍을 더한 것 |
| `meshes/` | URDF 의 `package://rl_recycling_description/meshes/...` |

## 몸의 구성

| 부분 | 링크 · 관절 | 자세히 |
|---|---|---|
| 차체 | `base_footprint` → `base_link` (+0.010 m) | 원점은 바퀴 축. 0.266 × 0.266 m 충돌 상자는 x = −0.064 에 있다 (앞 0.069 · 뒤 0.197). 앞 파이카메라가 더 나온다: Nav2 footprint 는 모든 충돌 모양에서 셈하고 (`engine/robot_body`), 앞 0.0855 · 뒤 0.197 · 폭 0.306 |
| 바퀴 | `wheel_left_joint` · `wheel_right_joint` | y = ±0.144. 엔진은 잰 바퀴 사이 0.287 m · 반지름 0.033 m 를 쓴다 (`engine/engine.hpp` 의 `wheel_separation` · `wheel_radius`) |
| 라이다 | `base_scan` | base_link 에서 (−0.024, 0, 0.122) |
| IMU | `imu_link` | (0, 0, 0.068) |
| 팔 | `link1` (base_link 에서 −0.092, 0, 0.091) → `joint1~4` → `end_effector_link` | joint1~3 ±π, joint4 −1.79 ~ 2.04 rad (엔진의 `kArmLower/Upper` 와 같다) |
| 그리퍼 | `gripper_left_joint` (+ `gripper_right_joint` mimic) | −0.010 ~ 0.019 m (손가락 하나) |
| 손목 D435 | `link5` → `wrist_bracket` → `camera_*` | 3D 프린트한 받침, 앞 아래로 30° (0.5236 rad) 숙임. 엔진은 프레임 `camera_color_optical_frame` · `camera_depth_optical_frame` 을 쓴다 |
| 파이카메라 | `base_link` → `pi_camera_link` (0.073, −0.011, 0.0468) → `pi_camera_optical_frame` | 원래 받침을 뒤집어 차체 셋째 층 앞에 매달았고 **똑바로 앞** 을 본다 (pitch 0). 보이는 모양은 `pi_camera_bracket` 메시 |

파이카메라의 자세는 메시에서 읽은 **어림값** 이다. 재고 나면 URDF 의 `pi_mount_joint` 를 고쳐야 한다.

## 메시

| 폴더 | 든 것 |
|---|---|
| `meshes/open_manipulator_x/` | 팔 링크 1–4 와 그리퍼 손바닥, srf-simulator `robotis/open_manipulator_x_description/meshes/` 그대로 (ROBOTIS, Apache License 2.0) |
| `meshes/turtlebot3_waffle_pi/left_tire.stl` · `right_tire.stl` | 바퀴, srf-simulator `robotis/turtlebot3_description/meshes/wheels/` 그대로 (ROBOTIS, Apache License 2.0) |
| `meshes/turtlebot3_waffle_pi/base_project3.stl` | 원래 파이카메라 받침을 뺀 차체 |
| `meshes/mount/` | 손목 받침 (`project3_wrist.stl` · `project3_link5.stl` · `project3_hardware.stl`), 뒤집은 파이카메라 받침 (`project3_pi_bracket.stl`), D435 몸체 (`RealSense-LICENSE`) |
| `meshes/make_project3_pi_bracket.py` | 원래 차체 메시 (srf-simulator `robotis/turtlebot3_description/meshes/bases/waffle_pi_base.stl`) 에서 `base_project3.stl` 과 뒤집은 파이카메라 받침을 만든다 |
