# physical-ai-ws

사람이 리더 로봇을 손으로 움직이면 팔로워 로봇이 따라 하고, 그것을 녹화하는 ws. 녹화는 나중에 모방학습에 쓴다. 짜임은 [multi-control-ws](../multi-control-ws) 와 같다 (`engine/` · `simulator/` · `viz/web` · 실행 스크립트).

- 로봇 = [recycling-ws](../recycling-ws) 의 로봇: OpenMANIPULATOR-X 가 달린 터틀봇, 손목 (link5) 에 RealSense D435. 몸 설명 (URDF · SRDF · 메시) 과 그리퍼 가림은 그 폴더의 것을 바로 읽는다. 고치려면 거기서 고친다.
- **리더** = 그 로봇. 팔과 바퀴의 토크를 끄고 사람이 움직이고 민다. **팔로워** = 같은 로봇 하나.
- 로봇 이름 = App 이름 (`leader` · `follower`). 실기와 시뮬이 같은 엔진 코드로 돈다 (OpenCR · LDS-03 · RealSense 장치만 바꿔 끼운다).
- 지금은 시뮬에서만 확인했고, 실물 로봇에서는 아직 돌리지 않았다.

![카메라가 본 팔로워 (앞) 와 리더 (뒤)](docs/images/web-camera.png)

## 해 보기 (시뮬레이터)

```bash
./run-simulator.sh --hand arm                              # 가짜 손이 팔만으로 집기 한 번
./run-simulator.sh --hand approach --record run.mcap       # 0.5 m 뒤에서 밀고 와서 집기 + 녹화
./run-viz-web.sh                                           # http://localhost:8080/ — 3D 맵의 두 로봇 · 카메라
./run-tests.sh
```

웹에서 두 로봇을 같이 보려면 Apps 탭에서 leader · follower 를 둘 다 "대상으로" 고르고 "3D 맵 열기" 를 누른다. 대상이 둘이면 텔레옵도 둘에게 간다.

## 켜고 끄기

팔과 바퀴는 따로 켠다. 둘 다 처음에는 꺼져 있다. **팔 토크를 끄면 팔이 떨어지니 잡고 있어야 한다.**

```bash
set=./build/physical_ai_set                                          # ./build.sh tools
$set --robot 127.0.0.1:9000 arm/set_torque false                     # 리더: 팔을 놓아준다
$set --robot 127.0.0.1:9000 wheel/set_torque false                   # 리더: 바퀴를 놓아준다 (밀 때만)
$set --robot 127.0.0.1:9001 leader_follower/enable_arm true          # 팔로워: 팔 따라가기
$set --robot 127.0.0.1:9001 leader_follower/enable_base true         # 팔로워: 바퀴 따라가기
```

| | 팔 | 바퀴 |
|---|---|---|
| 켜면 | 리더 자세로 천천히 맞춘 뒤 1:1 로 따라간다 | 리더 몸의 속도를 따라간다. 자리는 맞추지 않는다 |
| 거절 | 리더 토크가 켜져 있거나 모를 때, 이 로봇의 토크가 꺼져 있을 때 (까닭을 답한다) | 같다 |
| 리더 값이 0.2 s 끊기거나 OpenCR 이 빠지면 | 그 자리에 멈춰 있다가, 돌아오면 맞추기부터 다시 | 바로 0 이 되고 꺼진다. 다시 켜야 간다 |
| 끄면 | 그 자리를 지킨다 (토크는 그대로) | 바로 0 |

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

## 진짜 ↔ 복제

진짜 로봇과 똑같이 움직이는 시뮬 (복제) 을 만든다. 아직 실물이 없어서, 물리값을 몰래 어긋나게 한 시뮬이 진짜 역할 (truth) 을 한다. 둘 사이에는 실물 로봇과 같은 토픽 · 녹화만 오간다. 맞추고 따라가는 엔진은 [srf-twin](../../libs/srf-twin) 이고, 이 앱은 그것을 실행해 눈으로 확인한다.

```bash
./run-twin.sh                      # 왼쪽 "진짜" · 오른쪽 "복제". 왼쪽 창에서 W A S D 와 팔 슬라이더로 몬다
./run-twin.sh --demo approach      # 저절로 다가가서 집는다 (curve = 굽은 길)
./run-twin.sh --seed 102           # 숨긴 값이 다른 진짜. 처음 한 번은 맞추기를 한다 (8 분쯤)
```

복제 창에 진짜와의 차이가 맞추기 전 · 맞춘 뒤로 나온다 (관절 ° · 손끝 mm · 바퀴 ° · 몸 자리 mm · °). 몸 자리는 라이다로 잰다. 그래서 켤 때 진짜가 1 초쯤 서 있어야 한다. 창 아래 메뉴에서 보이는 것을 바꾼다: 맞춘 복제 · 안 맞춘 복제 · 거울 (진짜에서 잰 값을 그대로 그린다).

| 프로그램 | |
|---|---|
| `physical_ai_truth --seed N --answers DIR` | 진짜 역할. `--live` 는 창 · 실시간, `--motion arm --record FILE` 은 창 없이 동작 하나를 빨리 |
| `physical_ai_twin_calibrate --arm FILE --base FILE --out DIR` | 정해진 두 동작의 녹화로 물리값 30 개를 찾는다. `found.yaml` · `sigma.yaml` · `report.txt` (녹화로 못 가리는 값은 "가릴 수 없음"). 잔차가 크면 실패로 끝난다 |
| `physical_ai_twin --found FILE --robot HOST:PORT` | 복제. 진짜의 App 에서 받기만 한다 |
| `physical_ai_twin_score` | 채점. 숨긴 값을 읽는 것은 이것뿐이다 (맞추기가 그 폴더를 열면 시험이 실패한다) |

웹에서 겹쳐 보기: `./run-viz-web.sh` → Apps 탭에서 truth · twin 을 둘 다 "대상으로" → "3D 맵 열기". 텔레옵은 진짜만 듣는다. 웹의 자리는 바퀴로 센 것이라 몸이 미끄러진 차이는 안 보인다.

진짜 로봇이 생기면 `--record` 로 같은 두 동작을 녹화해 맞추고 `./run-twin.sh --robot HOST:PORT --found FILE` 로 붙인다. 그 동작을 진짜 로봇에 보내는 프로그램은 아직 없다.

아직 안 되는 것: 로봇이 스캔한 방을 시뮬의 세상으로 만드는 일 (`physical_ai_map_world`) 은 시험 중이고 합격선을 못 넘었다 (진짜와 견준 깊이가 중앙 7 cm, 목표 3 cm). `./build.sh all` 은 이 프로그램을 만들지 않는다.

## 시뮬에서 잰 값

`./build/physical_ai_trial` 이 찍는다 (씨 8 개). 2026-12-23.

| | |
|---|---|
| 집기 성공 | 팔만 8/8 · 다가가서 (팔로워가 선 자리를 보고 겨눔) 8/8 · 다가가서 (안 보고) 0/8 |
| 팔 지연 | 관절 70 ~ 130 ms. OpenCR 상태를 실기처럼 20 Hz 로 주면 90 ~ 160 ms |
| 팔 어긋남 (팔만 집기) | joint2 중앙 1.2° · 95 % 5.0°, joint3 1.0° · 4.2°, joint4 0.9° · 10.1° |
| 직진 2 m | 팔로워가 중앙 66 mm · 최대 85 mm 덜 간다 |
| 제자리 90° | 팔로워가 중앙 8.4° 덜 돈다 |
| 다가가기 (0.5 m, 15° 튼 길) | 앞으로 13 mm · 옆으로 33 mm |
| 빨리 밀기 (평균 0.12 m/s, 2 m) | 리더 바퀴가 미끄러져 중앙 205 mm · 최대 610 mm |

- 바퀴는 위치를 맞추지 않으므로 어긋남이 쌓인다. 사람이 팔로워를 보고 고치는 것이 전제다.
- 시뮬의 씨는 물체 자리 · 로봇을 놓는 오차 · 미는 빠르기만 바꾼다. 물리는 늘 같아서 씨마다 어긋남이 거의 같다. 실물에서는 더 흩어진다.
- 시뮬의 바퀴 모터는 짐이 걸리면 명령보다 3 % 쯤 느리게 돈다 (속도 비례 제어만). 직진 어긋남의 대부분이 이것이라 실물에서는 다를 수 있다. 토크를 끈 바퀴의 뻑뻑함 (0.05 N·m·s/rad) 도 잰 값이 아니다.
- 토크를 끈 팔은 시뮬에서도 처진다: 손을 놓으면 0.5 s 에 joint2 가 36° 떨어진다.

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
engine/       engine (노드 묶음) · main (실기) · (leader_follower 노드는 srf-teleop, torque 노드는 opencr-srf)
simulator/    simulation (월드 + 두 로봇) · robot (손으로 잡는 로봇) · operator (가짜 손) · trial · replay · world
tools/        trial (숫자 표) · replay (녹화 되틀기) · set (서비스 켜고 끄기)
twin/         실행하는 것: truth (진짜 역할) · twin (복제) · calibrate (물리값 맞추기) · score (채점) · map_world (스캔한 방, 시험 중). 엔진은 srf-twin
tests/        리더 링크 · 물리 시뮬 (따라가기의 안전 규칙은 srf-teleop, 맞추기 계산은 srf-twin 의 tests/)
viz/web/      있는 플러그인만 붙인 웹 viz
artifacts/    App 마다 설정
```

두 로봇은 토픽 이름이 같아서 App 끼리 바로 이으면 `cmd_vel` · `tf` 가 섞인다. 그래서 팔로워 안에 리더만 보는 작은 App (`leader_link`) 을 따로 둔다. 이 App 은 아무것도 내지 않는다.
