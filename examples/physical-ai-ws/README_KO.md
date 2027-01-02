[English](README.md) · 한국어

# physical-ai-ws

**한 대를 손으로 움직이면, 다른 한 대가 따라 한다.** 그 모두를 녹화해 두었다가 나중에 로봇을 가르치는 데 쓴다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-examples).

```mermaid
flowchart LR
    H["사람 손"] --> L["리더 로봇<br/>토크 끔"]
    L -- "관절 · 바퀴<br/>토크 상태" --> K["leader_link<br/>받기만"]
    K --> F["leader_<br/>follower"]
    F -- "팔 명령" --> A["팔로워 팔"]
    F -- "바퀴 명령" --> M["twist_mux<br/>충돌 감시"]
    M --> B["팔로워 바퀴"]
    A --> R[("run.mcap")]
    B --> R
```

| 파일 하나에 모두 | 쌍둥이도 있다 | 여기서 시작한다 |
|---|---|---|
| 팔로워의 관절, 바퀴, 카메라, 명령이 [녹화 하나](#녹화와-되틀기)에 들어간다. | 시뮬레이션 복제를 로봇처럼 움직일 때까지 맞춘다. 나아진 곳도 나빠진 곳도 [잰 값](#잰-값)에 있다. | [해 보기](#해-보기-시뮬레이터)는 시뮬레이터에서 가짜 손으로 한다. 진짜 로봇에서는 아직 돌려 보지 않았다. |

## 무엇이 들어 있나

사람이 리더 로봇을 손으로 움직이면 팔로워 로봇이 따라 하고, 그것을 녹화하는 ws. 녹화는 나중에 모방학습에 쓴다. 짜임은 [multi-control-ws](../multi-control-ws) 와 같다 (`engine/` · `simulator/` · `viz/web` · 실행 스크립트).

- 로봇 = [recycling-ws](../recycling-ws) 의 로봇: OpenMANIPULATOR-X 가 달린 터틀봇, 손목 (link5) 에 RealSense D435. 몸 설명 (`configs/robots/`), 로봇 설정 (`configs/simulator/robots/`), 그리퍼 가림 (`configs/`), 펌웨어는 이 ws 의 복사본이다: 고치려면 여기서 고친다.
- **리더** = 그 로봇. 팔과 바퀴의 토크를 끄고 사람이 움직이고 민다. **팔로워** = 같은 로봇 하나.
- 로봇 이름 = App 이름 (`leader` · `follower`). 실기와 시뮬이 같은 엔진 코드로 돈다 (OpenCR · LDS-03 · RealSense 장치만 바꿔 끼운다).
- 지금은 시뮬에서만 확인했고, 실물 로봇에서는 아직 돌리지 않았다.

## 흐름

따라가기의 상태 (꺼짐 → 맞추기 → 1:1 → 멈춤) 와 안전 규칙: [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop/blob/main/docs/architecture_KO.md#상태). 진짜와 복제의 흐름은 [아래](#진짜--복제).

![웹의 카메라 탭: 팔로워 (위) 와 리더 (아래) 의 손목 카메라. 색 · 깊이 · 점](docs/images/web-camera.png)

## 해 보기 (시뮬레이터)

```bash
./run-simulator.sh --hand arm                              # 가짜 손이 팔만으로 집기 한 번
./run-simulator.sh --hand approach --record run.mcap       # 0.5 m 뒤에서 밀고 와서 집기 + 녹화
./run-viz-web.sh                                           # http://localhost:8080/ — 3D 맵의 두 로봇 · 카메라
./run-tests.sh
```

웹에서 두 로봇을 같이 보려면 Apps 탭에서 leader · follower 를 둘 다 "대상으로" 고르고 "3D 맵 열기" 를 누른다. 대상이 둘이면 텔레옵도 둘에게 간다.

![3D 맵: 책상 앞의 팔로워와 그 옆의 리더, 손목 카메라가 본 점](docs/images/web-3d.png)

## 켜고 끄기

팔과 바퀴는 따로 켠다. 둘 다 처음에는 꺼져 있다. **팔 토크를 끄면 팔이 떨어지니 잡고 있어야 한다.**

```bash
set=./build/physical_ai_set                                          # ./build.sh tools
$set --server 127.0.0.1:9000 arm/set_torque false                     # 리더: 팔을 놓아준다
$set --server 127.0.0.1:9000 wheel/set_torque false                   # 리더: 바퀴를 놓아준다 (밀 때만)
$set --server 127.0.0.1:9001 leader_follower/enable_arm true          # 팔로워: 팔 따라가기
$set --server 127.0.0.1:9001 leader_follower/enable_base true         # 팔로워: 바퀴 따라가기
```

| | 팔 | 바퀴 |
|---|---|---|
| 켜면 | 리더 자세로 천천히 맞춘 뒤 1:1 로 따라간다 | 리더 몸의 속도를 따라간다. 자리는 맞추지 않는다 |
| 거절 | 리더 토크가 켜져 있거나 모를 때, 이 로봇의 토크가 꺼져 있을 때 (까닭을 답한다) | 같다 |
| 리더 값이 0.2 s 끊기거나 OpenCR 이 빠지면 | 그 자리에 멈춰 있다가, 돌아오면 맞추기부터 다시 | 바로 0 이 되고 꺼진다. 다시 켜야 간다 |
| 끄면 | 그 자리를 지킨다 (토크는 그대로) | 바로 0 |
| 이 로봇의 E-STOP 이나 E-PAUSE 가 걸리면 | 꺼진다. 팔은 떨어지거나 (E-STOP) 그 자리를 지킨다 (E-PAUSE). 풀 때까지 거절하고, 푼 뒤 사람이 다시 켠다 | 바로 0, 나머지는 같다 |

상태와 까닭은 팔로워의 `leader_follower/state` 에 나온다. 바퀴 명령은 twist_mux 를 거쳐 (viz 텔레옵이 이긴다) 앞 6 cm 에 뭔가 있으면 collision_monitor 가 세운다.

토크 상태는 마지막으로 보낸 값이다 (펌웨어가 알려 주지 않는다). OpenCR 이 다시 이어지면 "모름" 이 되니 `set_torque` 를 다시 부른다.

### 설정

`artifacts/<로봇>/configs/app.yaml` 을 읽는다. `configs.leader_follower` 가 있는 로봇이 팔로워다 ([leader_follower.yaml](artifacts/follower/configs/leader_follower.yaml): 리더의 주소 + 노드 파라미터).

| 파라미터 | 기본 | |
|---|---|---|
| `align_speed` · `align_gripper_speed` | 0.3 rad/s · 0.01 m/s | 맞추는 빠르기 |
| `align_tolerance` | 0.1 rad | 팔로워의 잰 관절이 이 안에 들면 1:1 |
| `max_joint_speed` · `max_gripper_speed` | 1.4 rad/s · 0.1 m/s | |
| `lower_limits` · `upper_limits` | OpenMANIPULATOR-X 순정 | joint1 ~ 4 · 그리퍼 |
| `gripper_closing` | 0.005 m | 리더 그리퍼가 이보다 닫히면 끝까지 조인다 |
| `max_linear_speed` · `max_angular_speed` | 0.22 m/s · 1.0 rad/s | |
| `max_linear_accel` · `max_angular_accel` | 1.0 m/s² · 4.0 rad/s² | 멈출 때 (끊김 · 끄기) 는 쓰지 않는다 |
| `linear_deadband` · `angular_deadband` | 0.005 m/s · 0.03 rad/s | 이보다 느리면 0 |
| `leader_timeout` | 0.2 s | |

## 녹화와 되틀기

`--record FILE.mcap` (시뮬레이터 · 실기 둘 다) 은 팔로워 App 의 토픽을 한 파일에 담는다: `leader/joint_states` · `joint_states` (둘 다 바퀴 속도까지) · `arm_joint_command` · `cmd_vel` · `odom` · `scan` · `arm/torque_state` · 카메라의 색 · 깊이 · `camera_info` · `desk_camera/color/image_raw` · `tf` · `tf_static` · `robot_description` · `leader_follower/state`. `srf bag info` · `export` 로 본다.

```bash
./build/physical_ai_replay run.mcap        # 녹화의 명령을 시뮬 팔로워에 같은 박자로 넣고, 관절 · 바퀴가 얼마나 다르게 움직였는지 찍는다
```

실물 녹화를 넣으면 실물과 시뮬의 차이가 나온다. 물체는 정해진 자리에 놓이므로 물체에 닿는 구간의 숫자는 그만큼 덜 믿는다.

### 월드 파일

월드는 `configs/simulator/worlds/` 에 있다: 시뮬레이터는 `desk.yaml` (다른 파일은 `--world 파일.yaml`), 진짜 역할과 복제는 `room.yaml` · `desk-room.yaml` (이음매가 있는 `…-seams.yaml`). 모두 `configs/simulator/worlds/parts/` 의 조각 (바닥 · 벽 · 이음매 · 책상 · 로봇) 을 모은 것이다. 이 파일을 고쳐 저장하고 다시 켜면 그대로 나온다: 손으로, 또는 화면에서 끌어 옮기는 편집기로 (`srf-simulator` 를 지으면 나온다). 가짜 손 (`--hand`) 은 책상 자리를 알고 로봇을 스스로 그 앞에 놓는다: 책상을 옮기면 `simulator/operator.cpp` 도 맞춘다.

```bash
srf_simulator_editor configs/simulator/worlds/desk.yaml --package physical_ai_description=configs/robots/physical_ai_description
```

## 진짜 ↔ 복제

진짜 로봇과 똑같이 움직이는 시뮬 (복제) 을 만든다. 아직 실물이 없어서, 물리값을 몰래 어긋나게 한 시뮬이 진짜 역할 (truth) 을 한다. 둘 사이에는 실물 로봇과 같은 토픽 · 녹화만 오간다. 맞추고 따라가는 엔진은 [srf-twin](https://github.com/dooboostore-robotics/srf-twin/blob/main/README_KO.md) 이고, 이 앱은 그것을 실행해 눈으로 확인한다.

```mermaid
flowchart LR
    T["진짜 역할<br/>truth :9310"] -- "동작 둘 녹화" --> C["맞추기<br/>calibrate"]
    C --> Y["found.yaml<br/>fit.json"]
    Y --> W["복제<br/>twin :9311"]
    T -- "명령 · 관절<br/>· scan" --> W
    W --> D["차이<br/>° · mm"]
```

```bash
./run-twin.sh                      # 왼쪽 "진짜" · 오른쪽 "복제". 왼쪽 창에서 W A S D 와 팔 슬라이더로 몬다
./run-twin.sh --demo approach      # 저절로 다가가서 집는다 (curve = 굽은 길)
./run-twin.sh --seed 102           # 숨긴 값이 다른 진짜. 처음 한 번은 맞추기를 한다 (3–13 분)
```

![왼쪽 "진짜", 오른쪽 복제: 굽은 길을 간 뒤의 차이](docs/images/truth-twin.jpg)

복제 창에 진짜와의 차이가 맞추기 전 · 맞춘 뒤로 나온다 (관절 ° · 손끝 mm · 바퀴 ° · 몸 자리 mm · °). 몸 자리는 라이다로 잰다. 그래서 켤 때 진짜가 1 초쯤 서 있어야 한다. 창 아래 메뉴에서 보이는 것을 바꾼다: 맞춘 복제 · 안 맞춘 복제 · 거울 (진짜에서 잰 값을 그대로 그린다).

| 프로그램 | |
|---|---|
| `physical_ai_truth --seed N --answers DIR` | 진짜 역할. `--live` 는 창 · 실시간, `--motion arm --record FILE` 은 창 없이 동작 하나를 빨리 |
| `physical_ai_twin_calibrate --robot NAME --arm FILE --base FILE --out DIR` | 정해진 두 동작의 녹화로 물리값 30 개를 찾는다. `found.yaml` · `sigma.yaml` · `fit.json` (값과 불확실도를 하나로, 학습의 흔들기가 읽는다. 어느 로봇에서 쟀는지 `--robot` 의 이름이 적힌다) · `report.txt` (녹화로 못 가리는 값은 "가릴 수 없음"). 잔차가 크면 실패로 끝난다 |
| `physical_ai_twin --found FILE --server HOST:PORT` | 복제. 진짜의 App 에서 받기만 한다 |
| `physical_ai_twin_score` | 채점. 숨긴 값을 읽는 것은 이것뿐이다 (맞추기가 그 폴더를 열면 시험이 실패한다) |

truth · twin · 시뮬레이터의 App 은 이 PC 에서만 붙을 수 있다 (127.0.0.1). 다른 기기에서 붙으려면 `--bind 0.0.0.0` 을 준다. 누가 붙어도 되나는 app.yaml 의 `network.security` 가 정한다: 지금은 `false` (개발 중, 누구나), `true` 면 `network.clients` 에 적은 App 만. 답 폴더 (`--answers`) 하나는 진짜 하나의 것이라, 다른 씨가 쓰려 하면 멈춘다.

웹에서 겹쳐 보기: `./run-viz-web.sh` → Apps 탭에서 truth · twin 을 둘 다 "대상으로" → "3D 맵 열기". 텔레옵은 진짜만 듣는다. 웹의 자리는 바퀴로 센 것이라 몸이 미끄러진 차이는 안 보인다.

진짜 로봇이 생기면 `--record` 로 같은 두 동작을 녹화해 맞추고 `./run-twin.sh --server HOST:PORT --found FILE` 로 붙인다. 그 동작을 진짜 로봇에 보내는 프로그램은 아직 없다.

아직 안 되는 것: 로봇이 스캔한 방을 시뮬의 세상으로 만드는 일 (`physical_ai_map_world`) 은 시험 중이고 합격선을 못 넘었다 (진짜와 견준 깊이가 중앙 7 cm, 목표 3 cm). `./build.sh all` 은 이 프로그램을 만들지 않는다.

## 잰 값

모두 시뮬끼리, 노트북에서 쟀다. **진짜 로봇에서는 아직 안 쟀다.**

### 복제가 진짜를 얼마나 따라가나 (2026-12-23)

숨긴 물리값이 다른 진짜 8 대 (씨 201–208) 를 맞추기에 안 쓴 동작으로 채점했다. 8 대의 가운데값. 손목 카메라가 없는 로봇으로 잰 값이다 (12-23). 카메라를 단 로봇으로 다시 재는 중이다.

| | 보통 값 | 맞춘 뒤 | 나아진 것 |
|---|---|---|---|
| 굽은 길: 몸이 끝난 자리 | 81 mm · 4.9° | 8.9 mm · 0.38° (가장 나쁜 것 26 mm) | 8 / 8 |
| 다가가서 집기: 몸이 끝난 자리 | 16 mm | 2.8 mm | 8 / 8 |
| 집기: 팔 관절 RMS | 0.24° | 0.11° | 8 / 8 |
| **모델에 없는 효과를 넣으면**: 굽은 길, 몸 | 623 mm | **669 mm (더 나쁨)** | 2 / 8 |
| 맞추기 한 번 | | 3–13 분 (스레드 4) | |

### 리더 → 팔로워

아직 근거를 남기고 잰 값이 없다. `./build/physical_ai_trial` 이 집기 성공 · 팔 지연 · 어긋남을 씨 8 개로 찍는다.

- 바퀴는 위치를 맞추지 않으므로 어긋남이 쌓인다. 사람이 팔로워를 보고 고치는 것이 전제다.
- 시뮬의 씨는 물체 자리 · 로봇을 놓는 오차 · 미는 빠르기만 바꾼다. 물리는 늘 같아서 씨마다 어긋남이 거의 같다. 실물에서는 더 흩어진다.
- 토크를 끈 바퀴의 뻑뻑함 (0.05 N·m·s/rad) 은 잰 값이 아니다.

## 카메라

| | 토픽 | 기본 |
|---|---|---|
| 손목 D435 (로봇마다) | `camera/color/image_raw` · `camera/depth/image_rect_raw` (5 Hz) · `camera/depth/color/points` (5 Hz), 자리는 TF | 켬. `--no-camera` 로 끈다 |
| 책상 옆에 세운 것 | `desk_camera/color/image_raw`, 자리는 TF 에 없다 | 끔. 시뮬레이터 `--desk-camera`, 실기는 app.yaml 의 `configs.desk_realsense` |

도는 중에는 `realsense` 노드의 파라미터 `enable_color` · `enable_depth` · `pointcloud` 로 끄고 켠다. 점구름을 받는 노드가 아직 없어 바닥 맞춤 · 몸 상자 거르기 (recycling-ws 의 depth_processor) 는 달지 않았다.

## 실기 로봇

아직 실물에서 돌리지 않았다. 가짜 OpenCR (시리얼 줄만 흉내) 두 대로 아래 프로그램이 끝까지 도는 것만 보았다.

```bash
./build.sh robot
./build/physical_ai_robot --name leader   --config artifacts/leader/configs/app.yaml   --opencr /dev/opencr
./build/physical_ai_robot --name follower --config artifacts/follower/configs/app.yaml --opencr /dev/opencr --record run.mcap
```

처음 켤 때: 바퀴를 띄우고, 팔로워 팔 둘레를 비우고, 팔만 먼저 켠다. 바퀴 부호는 recycling-ws 의 로봇 (pak · pa23) 과 같다고 보았다. 손목 카메라의 설정은 [realsense.yaml](artifacts/follower/configs/realsense.yaml) 이다.

## 폴더

```
configs/      app.yaml · robots/ (로봇마다 파일 하나) · worlds/ · 그리퍼 가림
engine/       engine (노드 묶음) · description/ (URDF, SRDF, 메시) · (leader_follower 노드는 srf-teleop, torque 노드는 opencr-srf)
real/         main: 로봇에서 도는 프로그램
simulator/    simulation (월드 + 두 로봇) · robots/ (손으로 잡는 로봇) · operator (가짜 손) · trial · replay · world/
tools/        trial (숫자 표) · replay (녹화 되틀기) · set (서비스 켜고 끄기)
twin/         실행하는 것: truth (진짜 역할) · twin (복제) · calibrate (물리값 맞추기) · score (채점) · map_world (스캔한 방, 시험 중). 엔진은 srf-twin
tests/        리더 링크 · 물리 시뮬 (따라가기의 안전 규칙은 srf-teleop, 맞추기 계산은 srf-twin 의 tests/)
viz/web/      있는 플러그인만 붙인 웹 viz
firmware/     OpenCR 보드의 프로그램
artifacts/    App 마다 설정
```

두 로봇은 토픽 이름이 같아서 App 끼리 바로 이으면 `cmd_vel` · `tf` 가 섞인다. 그래서 팔로워 안에 리더만 보는 작은 App (`leader_link`) 을 따로 둔다. 이 App 은 아무것도 내지 않는다.
