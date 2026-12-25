[English](architecture.md) · 한국어

# 구조 — recycling-ws

이 문서는 **무엇이 어디에 있고, 어느 프로세스가 돌리고, 데이터와 모델이 어떻게 흐르는지** 를 한 쪽에 보여 준다.
노드와 토픽은 [engine.md](engine_KO.md), 미션 흐름은 [mission.md](mission_KO.md) 와 [software-architecture/](software-architecture/README_KO.md) 에 있다.

## 1. 저장소

| 폴더 | 든 것 |
|---|---|
| `engine/` | 로봇 프로그램. `engine.cpp` 가 노드를 짜고 `run.cpp` 가 진짜 장치를 끼운다. `nodes/` = mission · nav · vla · status · camera, `description/` = URDF · SRDF · 메시. 장치 드라이버 (OpenCR · LDS-03 · RealSense 와 그 센서 / 제어 노드) 는 submodule `../../libs/opencr-srf`, `../../libs/lds03-srf`, `../../libs/realsense-srf` 에서 온다 |
| `object-detector/` · `cartographer/` | PC 에서 돌며 로봇에 붙는 프로그램: 물체 찾기 (3D 재구성 + 검출 서버), 그리고 Pi 에 맡기지 않을 때의 SLAM |
| `simulator/` | `main.cpp` 가 드라이버의 가짜 장치를 같은 `Engine` 에 끼운다. `world/` 미로 · 물품 · 수거함, `robot/` 로봇 물리, `panels/` 창의 패널, `assets/` 원본 사진, `tools/` 그림 뽑기 · 데이터셋 · VLA 시범 · 시험 스크립트 |
| `viz/web/` | 웹 viz 관문 (C++) + 브라우저 플러그인 (`www/plugins/`) |
| `tools/` | AI 서버 (`detector.py` 검출, `vla_server.py` VLA, `cloude/` AI API 관문), 크로스 빌드 (`cross/`) |
| `ml/` | 학습 — `yolo-obb` · `yolo-seg` · `detector` (검출), `vla` (SmolVLA), `vlm` · `llm` (지금 엔진은 안 쓴다) |
| `data-maker/` | 진짜 로봇 사진 모으는 앱 (`maker/`), 라벨러를 켜는 스크립트 (`run-labeler.sh`, 라벨러는 `../../libs/data-studio`), 시뮬레이터 데이터 엔진 (`engines/`) |
| `artifacts/` | `srf_recycling_ws/` = `maps/` 지도 + 마커, `configs/` 정책 · 자세 · 모델 고르기 · 검출 거르기; `models/` · `ml/` 모델 (git 밖), `logs/` |
| `tests/` | 단위 시험 (`srf_recycling_ws_tests`) |

## 2. 프로세스

```mermaid
flowchart LR
  subgraph PI["로봇 pak (Raspberry Pi)"]
    REAL["srf_recycling_ws_real<br/>(엔진 + 진짜 장치)"]
    OPENCR["OpenCR 펌웨어<br/>바퀴 · 팔 · 그리퍼 · IMU"]
    REAL -- "/dev/opencr 115200" --> OPENCR
  end
  subgraph PC["PC (pa200)"]
    SIM["srf_recycling_ws_simulator<br/>(엔진 + MuJoCo 미로)"]
    VIZ["웹 viz 관문 :8080<br/>peer :9100"]
    ODP["object-detector"]
    DET["검출 서버 :8768"]
    VLA["VLA 서버 :8766"]
  end
  BROWSER["브라우저"] --> VIZ
  VIZ -- "srf peer :9000" --> REAL
  VIZ -. "또는" .-> SIM
  ODP -- "srf peer :9100" --> VIZ
  ODP -- "HTTP /detect" --> DET
  REAL -- "HTTP /act (켰을 때)" --> VLA
  SIM -. "HTTP /act" .-> VLA
```

- **진짜 로봇과 시뮬레이터는 같은 `Engine` 을 쓴다** — 미션 · Nav2 · MoveIt 코드가 한 벌이라, 시뮬레이터에서 고친 동작이 그대로 진짜 로봇에 간다. 다른 것은 장치 (진짜 / 가짜) 와 시계 (진짜 / 시뮬) 뿐이다.
- 로봇은 모델을 돌리지 않는다 — Pi 에서는 너무 느리다. 모델은 PC 의 서버에 있고 HTTP 로 부른다. 서버가 없거나 느리면 로봇은 정해진 동작으로 한다.

## 3. 엔진 안 (요약)

```mermaid
flowchart TB
  CAM["RealSense 색 / 깊이"] --> DETN["object_detector<br/>(PC 프로그램)"]
  DETN -- "shape_* 마커 · seen · shapes" --> MM["mission_manager<br/>(판단 · 차례 · 다시 시도)"]
  MM -- "navigate_through_poses" --> NAV["Nav2 (bt_navigator…)"]
  CELL["nav_cell_planner<br/>(viz 용)"] --> NAV
  MM -- "vla_pick (고를 때만)" --> VP["vla_pilot"]
  MM -- "cmd_vel_recycle (50)" --> TM["twist_mux"]
  NAV -- "cmd_vel_nav (10)" --> TM
  VP --> TM
  TM --> SM["velocity_smoother → collision_monitor → cmd_vel"]
  MM -- "arm_joint_command_mission (50)" --> JM["joint_state_mux"]
  VP --> JM
  JM --> ARM["arm_command_controller → OpenCR"]
```

- 바퀴 명령 하나와 팔 명령 하나만 나간다. 우선순위 mux 가 고른다 (teleop 100 > 미션 50 > servo 40 / Nav2 · MoveIt 10). 까닭과 자세한 것: [software-architecture/05](software-architecture/05-communication-and-cancel_KO.md).
- 자기 위치: EKF (odom) + Cartographer (map). 켜면 `artifacts/srf_recycling_ws/maps/map.json` 의 마지막 지도와 자리에서 이어 간다.

## 4. 데이터 · 모델 흐름

```mermaid
flowchart LR
  SIMD["simulator/tools/dataset.cpp<br/>(정답이 저절로)"] --> LJ["labels.jsonl"]
  MAKER["data-maker (진짜 로봇 사진)"] --> LAB["라벨러 (초안 + 손질)"] --> LJ
  LJ --> YOLO["ml/yolo-obb 바꾸기 → 학습"] --> MDL["artifacts/models/detector/NAME"] --> DS["검출 서버 :8768"]
  DEMO["simulator/tools/vla_demos.cpp<br/>(정답을 아는 선생, --pick-only)"] --> LR["ml/vla/to_lerobot.py"] --> TR["lerobot-train (smolvla_base)"] --> RUN["artifacts/ml/vla/runs/RUN/checkpoints"] --> VS["VLA 서버 :8766"]
```

- 어느 모델을 쓸지는 `artifacts/srf_recycling_ws/configs/ml/model.json` 이 정한다. 자세히: [ml/README.md](../ml/README_KO.md), [data-maker/README.md](../data-maker/README_KO.md).
- VLA 입력: RealSense 색 + 깊이, 상태 9 개 (관절 4 · 그리퍼 자리 · 그리퍼 전류 · 목표 xyz). 출력: 50 걸음의 동작 묶음 (속도 2 · 관절 4 · 그리퍼 · 끝남).
  모델의 상태 크기가 엔진과 다르면 서버가 거절한다 — `model.json` 의 VLA run 을 바꿀 때 확인해야 한다.
