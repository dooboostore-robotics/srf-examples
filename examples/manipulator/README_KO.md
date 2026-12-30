[English](README.md) · 한국어

# manipulator — srf-manipulation 을 시험하는 팔

작업대에 고정된 OpenMANIPULATOR-X 와 손목 D435 하나. 계획기 넷을 견주고, 강화학습 정책을 도는 중에 바꿔 끼우고, 팔의 물리값을 녹화에서 찾는다. 진짜 팔에서는 아직 안 돌렸다.

```mermaid
flowchart LR
  C["손목 카메라"] --> M["3D 지도"]
  M --> P["계획기 넷"]
  P --> T["궤적 제어기"]
  R["배운 정책<br/>fast · gentle"] --> L["rl_reach<br/>제어기"]
  T --> S{"switch_<br/>controller"}
  L --> S
  S --> A["팔"]
```

## 돌리기

| 명령 | 하는 일 |
|---|---|
| `./run-simulator.sh` | 시뮬레이터 창. 물건 넷이 있는 작업대. 오른쪽 탭에서 팔을 손으로 움직인다 |
| `./run-viz-web.sh` · `./run-viz-qt.sh` · `./run-viz-tui.sh` | 화면. MoveIt 탭에서 "둘러보기" 를 먼저 누르고, 목표를 정해 보낸다 |
| `./run-compare.sh` | 계획기 넷을 물건이 다른 작업대 여덟에서 견준다 (10 분쯤, 창 없이) |
| `./run-swap.sh` | 제어기와 정책을 도는 중에 바꾸며 같은 목표를 보낸다 (2 분쯤, 창 없이) |
| `./run-twin.sh` | 숨긴 물리값의 팔을 녹화하고 그 값을 찾는다 (3 분쯤, 창 없이) |
| `./run-tests.sh` | 시험 |
| `./run-real.sh` | 진짜 팔 (OpenCR · RealSense). 아직 안 돌렸다 |

팔은 켠 뒤 한 번 둘러보아야 한다. 3D 지도에 없는 물건은 모르고 간다 (`unseen_space: free`): 붙박이 팔은 둘러봐도 제 밑동 둘레를 못 봐서, 못 본 곳을 막으면 거의 모든 목표를 거절한다.

## 계획기 넷

같은 길 29 개 (`./run-compare.sh`, 2026-12-27, 시뮬, 깊이 잡음 있음):

| 계획기 | 도착 | 거절 | 못 감 | 닿음 | 계획 시간 | 움직인 시간 |
|---|---|---|---|---|---|---|
| 지도를 안 보고 곧게 | 23 | 0 | 7 | 11 | 1 ms | 2.6 s |
| `CartesianPlanner` | 10 | 19 | 0 | 0 | 45 ms | 3.2 s |
| `JointSpacePlanner` | 10 | 19 | 0 | 0 | 45 ms | 2.7 s |
| `RRTConnectPlanner` | 19 | 9 | 1 | 1 | 68 ms | 3.3 s |
| `TrajOptPlanner` | 20 | 9 | 0 | 0 | 453 ms | 3.7 s |

지도를 안 보는 줄은 길이 30 개다. 곧은 두 계획기는 지도로 확인만 하고, 막히면 거절한다. 아래 둘은 돌아가는 길을 찾는다.

`arrived` 관절이 0.05 rad 안에서 끝났다 · `refused` 길이 없다고 했다 · `touched` 물리 엔진이 본 닿음 (참값). 시작 자세부터 막혔거나 닿아 있는 길은 세지 않는다. 목표가 물건 속인 길도 있어서 거절이 맞을 때가 많다.

시뮬레이터를 빨리 감으면 (4 배속) 사진과 팔 자세의 때가 어긋나 3D 지도에 없는 물건이 생긴다. 그래서 `run-compare.sh` 는 제 속도로 돈다.

## 제어기에서 정책 바꾸기

`rl_reach_controller` 는 궤적 제어기와 같은 자리에 끼우는 srf-control 제어기다. 배우는 법과 정책 폴더는 [ml/README_KO.md](ml/README_KO.md).

```text
controller_manager/switch_controller   start [rl_reach_controller]  stop [joint_trajectory_controller]
파라미터 controller_manager · rl_reach_controller.policy = <폴더>      켜진 채로 정책만 바꾼다. 못 읽는 폴더는 거절하고 쓰던 것을 쓴다
토픽 rl_reach_controller/target_pose    (PoseStamped, base_link)       손끝이 갈 곳
```

MoveIt 으로 돌아오기 전에 궤적 제어기로 되바꾼다: MoveIt 은 켜져 있는 다른 제어기를 끄지 않는다.

같은 목표 20 개를 한 앱에서 차례로 (`./run-swap.sh --seed 2`, 시뮬):

| 누가 | 도착 | 손끝 오차 | 각 오차 | 걸린 시간 | 가장 빠른 관절 |
|---|---|---|---|---|---|
| MoveIt (JointSpace) | 6 / 20 | 6.8 mm | 1.8° | | 0.62 rad/s |
| `fast` | 15 / 20 | 3.6 mm | 2.1° | 1.6 s | 1.35 rad/s |
| `gentle` | 16 / 20 | 2.7 mm | 1.3° | 2.5 s | 0.75 rad/s |
| 다시 MoveIt | 6 / 20 | 6.8 mm | 1.8° | | 0.62 rad/s |

도착 = 손끝 5 mm · 숙인 각 3° 안. MoveIt 의 오차는 팔이 제 무게로 처지는 몫이다: 궤적은 관절 각을 그대로 보내고, 정책은 잰 손끝을 보고 고친다. 정책은 물건을 모른다. 빈 작업대에서만 쓴다.

## twin: 팔의 물리값 찾기

[twin/physics.hpp](twin/physics.hpp) 의 표 하나에 모터 세기, 마찰, 무게, 영점, 늦음 21 가지가 있다. `twin_truth` 가 seed 로 그 값을 숨겨 뽑아 팔을 움직이고 녹화하면, `twin_calibrate` 가 녹화만 보고 값을 찾고 (`srf_twin::fit_arm`), `twin_score` 가 찾을 때 안 쓴 동작으로 채점한다.

| 숨긴 팔 | 찾기 전 손끝 차이 (중앙 / 95 %) | 찾은 뒤 |
|---|---|---|
| seed 1 | 1.13 / 3.15 mm | 0.47 / 1.14 mm |
| seed 2 | 1.12 / 3.38 mm | 0.11 / 0.27 mm |
| seed 3 | 1.55 / 3.50 mm | 0.42 / 0.97 mm |

결과 `artifacts/twin/<seed>/found.yaml` 은 시뮬레이터의 물성 파일이다: `./run-simulator.sh --physics artifacts/twin/2/found.yaml`. `./run-swap.sh` 도 `--physics` 를 받는다. seed 2 의 팔에서 `fast` 는 13 / 20 (7.9 mm), `gentle` 은 15 / 20 (3.8 mm) 이었다: 보통 팔에서 배운 정책이라 조금 나빠진다.

- 녹화로 가릴 수 없는 값이 있다. `report.txt` 가 "가릴 수 없음" 이라고 적는다. 명령과 상태의 늦음은 합만 안다.
- 진짜 팔에 정해진 동작을 시키는 프로그램은 아직 없다. 그래서 진짜 팔로는 못 해 봤다.
- 진짜 팔을 옆에서 따라 하는 실시간 복제 (`srf_twin::LiveTwin`) 는 라이다가 있어야 해서 이 팔에는 못 쓴다.

## 폴더

다른 앱과 같은 모양이다 ([앱마다 같은 폴더 모양](../../README_KO.md)). 이 앱에만 있는 것: `engine/controllers/` 정책 제어기 · `engine/policy/` 정책 폴더 읽기 · `twin/` · `tools/` (compare · swap). `configs/robots`, `configs/worlds`, `engine/description`, `firmware` 는 일부러 둔 이 앱의 복사본이다.

ONNX Runtime 이 없어도 빌드된다. 그러면 정책만 안 켜진다 (macOS: `brew install onnxruntime`, 다른 자리는 `-DONNXRUNTIME_ROOT=`).
