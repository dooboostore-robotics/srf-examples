[English](README.md) · 한국어

# default_ws_description

default-ws 로봇의 몸 모델이다: ROBOTIS TurtleBot3 Waffle Pi + OpenMANIPULATOR-X 에 차체 앞 RealSense D435. 엔진, 시뮬레이터, 시험, viz 가 이 URDF 하나를 읽는다.
이 폴더만으로 선다: URDF 가 부르는 메시는 모두 여기 있고 `package://` 는 모두 `default_ws_description` 을 가리킨다. viz 는 `configs/app.yaml` 의 한 줄 (`packages`) 로 찾는다.

## 어디서 왔나

srf-simulator 가 주는 로봇 (`libs/srf-simulator/data/robots/`, dooboostore-robotics/srf-simulator 커밋 `c848316`) 을 **일부러 복사한 것**이다. 다른 로봇을 건드리지 않고 이 로봇만 고칠 수 있다:

| 여기 | 베껴 온 곳 (`libs/srf-simulator/data/robots/`) |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` | ROBOTIS turtlebot3_manipulation 에서 시작했다 |
| `srdf/turtlebot3_manipulation.srdf` (충돌로 안 치는 링크 쌍) | `robotis/turtlebot3_manipulation_description/srdf/` 그대로 |
| `meshes/turtlebot3_waffle_pi/` (차체, 바퀴 둘) | `robotis/turtlebot3_description/meshes/{bases,wheels}/` 그대로 |
| `meshes/open_manipulator_x/` (link1–5, 그리퍼 둘) | `robotis/open_manipulator_x_description/meshes/` 그대로 |

원본이 바뀌면 견주어 손으로 옮긴다. 저절로 다시 만드는 것은 없다.

## 바꾼 것과 까닭

- 앞 받침에 파이카메라 대신 RealSense D435 (`camera_joint` · `camera_*` 프레임 · `d435_mount`). 메시가 없어 둘 다 상자로 그린다
- 라이다: `base_scan` 은 원래의 LDS-01 원통이 아니라 이 로봇의 상자 모양 LDS 다
- 충돌 모양은 상자와 원통이다 (원본은 메시). 계획과 시뮬레이터가 빠르다

## 라이선스

기본 부품의 URDF 와 메시는 ROBOTIS (turtlebot3, turtlebot3_manipulation, open_manipulator) 의 것이다, Apache License 2.0 — https://github.com/ROBOTIS-GIT
