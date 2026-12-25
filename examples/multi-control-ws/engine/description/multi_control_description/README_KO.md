[English](README.md) · 한국어

# multi_control_description

이 앱이 시뮬레이션하는 로봇들이다: TurtleBot3 Waffle Pi, recycling-ws 의 로봇 (pak 과 pa23: Waffle Pi + OpenMANIPULATOR-X + 손목 D435 + 앞 파이카메라), 드론.
이 폴더는 혼자 선다. URDF 가 부르는 메시가 모두 여기 있고, 모든 `package://` 는 `multi_control_description` 을 가리킨다. viz 는 `artifacts/viz/configs/app.yaml` 의 한 줄 (`packages`) 로 찾는다.

## 어디서 왔나

다른 앱을 건드리지 않고 이 로봇들을 고칠 수 있게 **일부러 복사** 해 둔 것이다.

팔 달린 로봇은 recycling-ws 에서 (`examples/recycling-ws/engine/description/srf_recycling_ws_description/`, srf-examples 커밋 `4fe6062`):

| 여기 | 무엇 |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` · `srdf/turtlebot3_manipulation.srdf` | 같은 로봇: link, 관절, 한계, 충돌 모양, 무게, 제 몸 충돌 쌍. `package://` 이름만 다르다 |
| `meshes/turtlebot3_waffle_pi/base_project3.stl` | 원래의 파이카메라 받침을 뺀 몸체 |
| `meshes/mount/` | 손목 받침 (`project3_wrist` · `project3_link5` · `project3_hardware`), 뒤집어 단 파이카메라 받침 (`project3_pi_bracket`), D435 몸체 (`RealSense-LICENSE`) |

나머지는 srf-simulator 가 주는 로봇에서 (dooboostore-robotics/srf-simulator 커밋 `c848316`):

| 여기 | 복사해 온 곳 (`libs/srf-simulator/data/robots/`) |
|---|---|
| `urdf/turtlebot3_waffle_pi.urdf` | `robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf` |
| `urdf/drone.urdf` | `drone_description/urdf/drone.urdf`, 그대로 (메시 없음) |
| `meshes/turtlebot3_waffle_pi/` (몸체, 바퀴 둘, lds) | `robotis/turtlebot3_description/meshes/{bases,wheels,sensors}/`, 그대로 |
| `meshes/open_manipulator_x/` (link1–4, 그리퍼 손바닥 둘) | `robotis/open_manipulator_x_description/meshes/`, 그대로 |

원본이 바뀌면 손으로 옮겨야 한다. 이 파일들을 저절로 다시 만드는 것은 없다. 팔 달린 로봇은 사본이 다시 같아질 때까지 `tests/robot-description` 이 실패한다.

## 바꾼 것과 까닭

- `package://` 이름: 원래 패키지 대신 이 패키지
- 다른 것은 없다. 팔 달린 로봇의 카메라 프레임은 recycling-ws 의 것이다: `camera_color_optical_frame` · `camera_depth_optical_frame` (손목 D435) 과 `pi_camera_optical_frame` (앞). 팔 없는 로봇은 `camera_rgb_optical_frame` 을 그대로 쓴다

## 라이선스

기본 부품의 URDF 와 메시는 ROBOTIS 의 것이다 (turtlebot3, turtlebot3_manipulation, open_manipulator), Apache License 2.0 — https://github.com/ROBOTIS-GIT. D435 메시는 Intel 의 것 (realsense2_description), Apache License 2.0 — `meshes/mount/RealSense-LICENSE`. 드론은 srf-simulator 자신의 것 (MIT)
