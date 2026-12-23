# rgbd-slam

손에 든 RealSense (+ 라즈베리파이 하나) 로 큰 사무실을 걸으며 SLAM 하는 시험 ws. 바퀴 · IMU · 라이다가 없다 — 움직임을 아는 것은 카메라 (depth + 색) 뿐이다.
points-map-surface 와 같은 짜임 (engine · simulator · viz/web · 스크립트) 이되 로봇이 "손에 든 카메라" 하나다.

```
./run-simulator.sh               # 사람이 office (30 x 18 m) 를 계속 걷는다 (창). --walk once | off, --no-visual, --speed-walk 0.6, --speed 2, --seed 42, --wall-waviness 5
./run-simulator-vizweb.sh        # + 웹 Viz → http://localhost:8080/ (휴대폰에서도 보려면 앞에 BIND=0.0.0.0 → 터미널에 나온 주소와 PIN 6 자리)
./sim.sh                         # 창 없이 돌리고 walk_check 가 SLAM 위치 오차를 1 초마다 잰다 (SECONDS_TO_WALK=290 이 한 바퀴)
./record.sh                      # 재생 벤치용 기록 (월드 × 몸, SLAM 없이 원재료만) → artifacts/bench/recordings/*.mcap
./bench.sh configs/variants/*.yaml   # 기록 × cartographer 변형을 결정적으로 재생해 표 · CSV (artifacts/bench/results/<시각>/)
ICP_PARAMS="configs/icp_variants/icp_default.yaml configs/icp_variants/icp_lego.yaml" ./bench.sh configs/variants/baseline.yaml   # ICP odom 변형까지
```

## 실기 (손에 든 RealSense)
```
./run-real.sh                    # 카메라 + 웹 Viz → http://localhost:8090/ , 화면의 시작을 누르면 5 초 뒤 SLAM 과 기록 (artifacts/real/<시각>.mcap)
./run-real.sh --phone            # + 카메라에 묶은 아이폰 (USB, SensorStream 앱 — libs/iphone-srf): imu/data 를 내고 기록에 담는다. SLAM 에는 아직 안 쓴다. 웹의 iPhone 패널에 상태. 진짜 아이폰으로는 확인 전
./run-real.sh --replay F.mcap    # 카메라 대신 기록한 걸음을 같은 SLAM · 화면으로 다시 돌린다 (한 장이 ICP → 지도 → loop 까지 끝나야 다음 장을 준다: PC 가 바빠도 결과가 같다. 끝에 [replay] COUNT)
./run-real.sh --variant b        # 견줌용 설정 B (ICP 의 photometric · level_to_planes 를 켠다). 안 주면 A. 녹화 이름이 <시각>-A · -B.mcap, 준비 화면에도 [A] · [B]
BUILD=../build ./run-real.sh --splats configs/gaussian_splatting_real.yaml   # + 색 사진으로 스플랫을 배운다 (기본 끔, GPU). 지도를 저장하면 면이 들어간 뒤 splats.ply 도 적고, 불러오면 웹 3D 지도의 Splats 로 보인다. 저장은 그때까지 배운 것을 적는다 (진행: 진단의 gaussian_splatting)
PIN=1222 ./run-real.sh           # 고정판을 고른다 (없으면 가장 새것). BUILD=../build ./run-real.sh 는 직접 빌드한 것
```
- 고정판 (`artifacts/pinned/<이름>`, git 밖): 바이너리 · 설정 · URDF · www 를 한 폴더에. 작업 트리를 고쳐도 그대로 돈다. run-real.sh 는 빌드하지 않는다.
- 기록에 담는 것: tf · tf_static · odom (그날 돈 SLAM 의 결과 — `--replay` 는 쓰지 않고 새로 셈한다) · 깊이 (16UC1, 2×2 를 하나로 줄인 424×240) · 색 (848×480, 기본은 rgb8 그대로 — `--color-encoding jpeg --jpeg-quality 90` 이면 JPEG) · 구름 · 폰의 IMU · 렌즈 값 · 빌드 커밋 · 설정 전문. 깊이 · 색 · 렌즈 값이 있으면 `--replay` 가 구름부터 다시 만든다 (옛 녹화는 담긴 구름을 쓴다).
  폰의 원래 시각 = IMU 의 stamp − diagnostics 의 `clock_offset`, 도착 시각 = mcap 의 log time.
- SLAM / Map 패널: 지금 도는 SLAM 의 구성 (노드 · 플러그인 · 받는 값과 Hz) 과 저장할 때의 채우기 (3D 면 · 2D 지도). [시작] 전에도 "시작 전" 으로 보이고, 고른 채우기는 다음 SLAM 들에 먹힌다 — 앱이 쥐고 있어 브라우저를 닫아도 남고, 앱을 끄면 설정 파일 값으로 돌아간다.
- 장치 없이 시험: `rgbd_slam_real_test` (ctest, 약 70 초) — 가짜 D435 · 가짜 폰으로 시작 → 끝 세 번, 카메라 빠짐 → 다시 꽂힘, 기록, 재생.

### 폰이 묶인 각도 · 시각 차이 재기 (rgbd_slam_phone_align)
카메라 (ICP) 의 회전과 폰의 회전만으로 폰이 묶인 각도 (base_link → imu_link 의 rpy) 와 시각 차이를 한 번에 푼다. 어떤 각도로 묶어도 된다.
폰을 단단히 묶고, 벽 · 가구가 1 – 4 m 앞에 보이는 곳에서 **좌우 · 위아래 · 옆으로 (갸우뚱) 세 번씩, 한 번에 2 초쯤, ±25 – 30°** 로 돌린다. 이 18 초면 된다. 좌우로만 돌면 그 축 둘레의 각도를 모른다.
```
<빌드>/rgbd-slam/rgbd_slam_phone_align --robot 127.0.0.1:9000                                       # 실시간: run-real.sh --phone 에서 시작을 누른 뒤 붙는다. 3 초마다 답을 내고 믿을 만하면 끝난다
<빌드>/rgbd-slam/rgbd_slam_phone_align --bag artifacts/real/F.mcap --config configs/real.yaml       # 녹화. --seconds S: 앞 S 초만
```
못 믿을 때는 까닭과 할 일을 말한다 (끝 값 2): 덜 돌렸다 (각도 σ > 1°) · 카메라와 폰이 다르게 움직였다 (안 맞는 회전 > 12 %) · 돌리는 동안 각도가 달라졌다 (> 1.5°). 2° 까지의 헐거움은 못 알아챈다 — 답도 그만큼 (1 – 2°) 빗나간다.

시뮬레이터에서 잰 값 (2026-12-22, 세 번씩 26 초, 폰의 시각이 진짜로 10 ms 늦다):

| 묶은 각도 (roll · pitch · yaw) | 교실 · 아이폰 100 Hz | 사무실 · 안드로이드 200 Hz |
|---|---|---|
| 정면 0 · 0 · 0 | 0.13° · 10 ms | 0.40° · 10 ms |
| 뒤집음 180 · 0 · 0 | 0.07° · 10 ms | 0.39° · 10 ms |
| 거꾸로 0 · 0 · 180 | 0.07° · 10 ms | 0.33° · 10 ms |
| 가로로 세움 90 · 0 · 90 | 0.17° · 10 ms | 0.31° · 10 ms |
| 비스듬히 37 · -20 · 65 | 0.04° · 10 ms | 0.22° · 11 ms |

한 번씩만 돌려도 0.2°, 좌우로만 돌면 2.3° 빗나가고 "덜 돌렸다" 고 한다. 진짜 폰으로는 아직 안 해 봤다. 실물 D435 녹화 셋의 ICP 떨림은 이 식에서 "안 맞는 회전" 6 – 9 % 다.

시뮬레이터에 폰을 붙이기: `rgbd_slam_simulator --phone iphone|android --phone-rpy 37,-20,65 --wave 3` — 가짜 폰이 진짜 드라이버 노드로 `imu/data` 를 낸다 (참값은 `sim/phone`). `--record` 에도 담긴다. 몸은 무엇이든 되고 `--wave` 는 손 몸만.

### 걷는 순서
시작점에 테이프를 붙이고 벽 두 개의 길이를 줄자로 재 둔다. 걸음마다 5 초 가만히 → 좌우 · 위아래 · 옆으로 세 번씩, 한 번에 2 초쯤 ±25–30° 로 크게 돌리고 시작한다 (`--phone`: 폰이 묶인 각도 · 시각 차이를 잰다).
화면의 SLAM Test 패널이 축마다 돌린 양을 보이고, 다 되면 "각도 찾음 ✓" 과 높은 두 음, 60 초 안에 못 찾으면 까닭과 낮은 두 음을 낸다. 결과는 기록의 `handheld/phone_align` 에만 남고 SLAM · TF 에는 안 쓴다. 나중에 다시 재려면 `rgbd_slam_phone_align --bag F.mcap --config configs/real.yaml`.

| 단계 | 할 것 | 다음으로 넘어가는 기준 |
|---|---|---|
| 0. 연기 시험 | 켜고 30 초 들고만 있는다 → 끝 | USB 3.x, 카메라 · 점구름 · ICP 약 30 fps, 아이폰 fps 가 뜸, 버림 0 |
| 1. 제자리 | 왼쪽 360° → 오른쪽 360°, 두 번 | 끝 각도 3° 안 |
| 2. 짧은 고리 | 한 모서리 3 × 3 m 를 돌아 처음 본 곳으로 | loop 가 걸리고 끝 자리 10 cm 안 |
| 3. 교실 한 바퀴 | 벽을 따라 돌아 처음 본 곳으로, 두 번 | 벽이 한 겹, 줄자로 잰 두 벽과 2 % 안 |
| 4. 어려운 것 | 흰 벽 가까이 · 빨리 돌기 | 기록만 한다 |

0–1 단계에서 새 고정판이 안 되면 고치지 말고 `PIN=1222 ./run-real.sh --phone` 으로 한 번만 바꿔 끝까지 기록한다 (1222 의 기록에는 원본 영상 · 렌즈 값이 없다).

## 깊이 없이: 색 영상만, 또는 색 영상 + 폰 (visual_odometry)
```
./run-simulator-vizweb.sh --world classroom --odometry rgb-imu --phone iphone --config configs/app.yaml   # 색 영상 + 폰 IMU: 미터
./run-simulator-vizweb.sh --world classroom --odometry rgb --config configs/app.yaml                      # 색 영상만: 크기 모름 (configs/visual_odometry.yaml 의 camera_height 를 1.3 으로 주면 미터)
HEIGHT=1.3 IMU_XYZ=0,0,0.08 CALIBRATE=true ./visual-real.sh artifacts/real/F.mcap     # 실물 녹화: 깊이를 숨기고 돌려 깊이 ICP 와 견준다
```
- 깊이를 쓰지 않으니 2D · 3D 지도 (cartographer · 재구성) 가 없다: `odom` 과 특징점 지도 (`map_surface` 자리, 웹 · Qt 의 3D 지도가 그린다) 만. 크기를 모르거나 잃어버리면 진단의 `visual odometry` 에 뜬다.
- 알고리즘 · 파라미터 · 잰 값 · 한계: srf-localization README 의 visual_odometry. 시뮬의 폰은 시각이 10 ms 늦고 아이폰 앱은 중력을 뺀 가속도를 낸다고 넣어 두었다 (코드 — `simulator/main.cpp`).
- `rgbd_slam_visual_replay`: 녹화 하나를 `--odometry rgb | rgb-imu | icp` 로. 렌즈 값은 녹화의 `camera/color/camera_info`, 없으면 `rgbd_slam/engine_options` 의 공장 보정값. 폰이 묶인 각도 · 시각은 `tf_static`, 없으면 `handheld/phone_align`. 채점은 `visual_score.py`.
- **폰의 시각이 5 ms, 각도가 1° 만 틀려도 결과가 정해진다** (0.05 → 0.3 – 0.5 m). `visual_calibrate.py` (`CALIBRATE=true`) 가 참값 없이 다듬는다: 영상과 IMU 가 가장 덜 어긋나는 값. 시뮬에서 2° · -1° · 1.5° · 4 ms 틀리게 시작해 0.4° · 0.4 ms 안으로 돌아왔다. 다듬은 녹화의 숫자는 후하니, 찾은 값 (`IMU_RPY` · `IMU_LATE`) 을 다른 녹화에 넣어 확인한다.
- 실물에는 참값이 없다: `visual-real.sh` 의 숫자는 오차가 아니라 깊이 ICP 와의 차이다.

## 재생 벤치 (결정적 비교)
실시간 시뮬은 같은 seed · 같은 설정이어도 부하 · 타이밍에 따라 오차가 0.8 ~ 16 m 로 갈린다 — 그래서 알고리즘 비교는 기록을 재생해서 한다.
- 기록: `rgbd_slam_simulator --record F.mcap --duration S --world W --body B` — SLAM 노드 없이 (`EngineOptions::slam = false`) 카메라 구름 · tf (터틀봇 바퀴 odom) · tf_static ·
  robot_description · sim/truth (진실, 360° 회전 구간 `spin`) · rgbd_slam/engine_options (몸 설정 JSON) 를 담는다.
- 재생: `rgbd_slam_replay --bag F.mcap --params-file configs/variants/X.yaml` — 엔진과 같은 노드 (`Engine`, `drivers = false`) 를 inline 실행기 · 기록 시각 시계로 돌리고
  메시지마다 끝까지 처리한다 (cartographer `loop.synchronous`, 재구성 노드의 points 를 기다린다, icp 일꾼 수 고정). 같은 파일 · 같은 yaml → 같은 RESULT (시간 칸 빼고).
- 설정: `configs/cartographer.yaml` (기본값 — 라이브 시뮬도 `--config configs/app.yaml` 로 같은 것을 쓴다), 변형은 `configs/variants/*.yaml` 이 extends 하고 하나만 바꾼다.
- ICP odom: 라이브 시뮬은 몸에 맞는 파일을 쓴다 (RealSense 손 몸 = `configs/icp_odometry.yaml` 지면 분리, handheld_lidar = `configs/icp_odometry_lidar.yaml` CT-ICP, turtlebot = 바퀴 odom). 재생은 `--icp-params` 로 명시 (없으면 노드 기본값), 비교 변형은 `configs/icp_variants/`.
  몸마다 다른 값 (검색 창 · 높이 구간 · visual_topic) 은 코드 (robots/*.cpp) 에 두고 yaml 에 넣지 않는다 (yaml 이 코드보다 세서 모든 몸에 걸린다).
- 월드 seed: `--seed` 가 센서 잡음뿐 아니라 월드 (벽마다 굴곡 · 어긋남, 문이 달린 자리와 열린 각, coworking 물건 모양, maze 퍽 자리) 도 정한다. 2026-12-22 전의 기록은 월드 seed 가 고정 (coworking · maze 1, office 는 seed 없이 평평한 벽 · 문 없음) 이라 같은 `s42` 라도 새 기록과 월드가 다르다.
- 벽 굴곡: `--wall-waviness MM` (기준 평면에서 최대 ±MM, 기본 5 = DIN 18202 표 3 의 마감 벽 한계 4 m 에 10 mm, 0 = 완전한 평면). 깊이 카메라 · 3D 라이다가 휜 면을 본다. 값은 기록의 rgbd_slam/engine_options (`seed` · `wall_waviness_mm`) 에 남는다.
- 실물 흉내 (2026-12-22 실물 D435 녹화로 맞춤): 깊이 424×240 · 구름은 오는 장마다 (30 Hz), 깊이 잡음 (realsense-srf README 의 Simulator), 손 몸의 흔들림 (simulator/robots/hand_tremor.hpp — 위치 · 기울기 · 방향,
  `--seed` 를 따른다), 돌 때 빨라졌다 느려지는 것 (walker.hpp `surge`). `--no-noise` 면 깊이 잡음과 손 흔들림이 꺼진다. sim/truth 는 흔들린 몸의 x · y · z · yaw 다 (기울기는 없다). 그 전의 기록과 난이도가 달라 숫자를 바로 견주지 않는다.
- 교실 (`--world classroom`): 실물 녹화 (2026-12-22, 171532 · 172113 · 181941 · 182236) 의 길을 옮긴 11 × 17 m 방 한 바퀴 60 m — 0.67 m/s, 카메라 아래로 20° (`--tilt-deg` 로 바꾼다), 화이트보드 벽을 1 m 옆에 두고 14 m 지난다. `--walk once --duration 118` 이면 한 바퀴다.
- 색 화각 밖의 점: `--allow-no-texture-points` 면 깊이 화각 (90°) 전부를 구름에 담는다 (rgb 0 = 색 없음). 기록 하나로 있고 없고를 견줄 수 있다. 실기는 `configs/realsense_real.yaml` 의 `pointcloud.allow_no_texture_points` (기본 끔).
- 월드 (`--world office | coworking | maze | classroom`) 마다 길 (simulator/routes.hpp): 루프가 닫히고 제자리 360° (천천히 · 빠르게) · 좌우 둘러보기 · 뒤돌아 되걷기가 든다.

## 몸 (`--body`)
| 몸 | 센서 | odom | 구름 (SLAM 입력) |
|---|---|---|---|
| handheld | RealSense 하나 (앞, 10° 아래) | ICP | camera/depth/color/points |
| handheld2 | RealSense 둘 (앞 + 왼쪽 60°) | ICP | concatenated/pointcloud (concatenate_data) |
| handheld4 | RealSense 넷 (0 · 90 · 180 · 270° = 360° depth 고리, 같은 순간 — 넷이면 30/5 = 6 Hz) | ICP | concatenated/pointcloud |
| handheld_lidar | 3D 라이다 하나 (Livox Mid-360 꼴: 360° × -7 ~ 52°, 10 Hz · 2 만 광선, 1.42 m 에 앞으로 30°) | ICP | livox/lidar (재구성 없이 cartographer 로 바로) |
| turtlebot · turtlebot2 | RealSense 하나 · 앞뒤 둘 (0.3 m) | 바퀴 + 자이로 | 위와 같다 |

- 3D 라이다는 srf-simulator 의 `sensors/lidar_3d.hpp` (`SimulatedLidar3d` 플러그인): 월드 물리 형상 (MuJoCo) 에 광선 (`RaySnapshot::rays` = mj_multiRay), 걸음 (10 ms) 마다 그 자세에서 쏴 장 안의 움직임이 번진다.
  필드 x · y · z · intensity · time (장 시작에서 지난 초 — velodyne/rslidar 와 같은 이름, 움직임 보정용. 지금 받는 쪽은 안 쓴다). intensity 는 0 (형상에 반사율이 없다).
  무늬 `--lidar-pattern nonrepetitive` (기본: 한 장에 한 바퀴 + 높이 황금비 수열, 장마다 방위를 비켜 오래 볼수록 촘촘) · `rings` (`--lidar-rings 32` 줄 회전형), `--lidar-rays 20000`.
- handheld_lidar 는 3D 표면 (map_surface) 이 없다: TSDF 가 카메라처럼 앞 (z > 0) 만 넣는다 — 360° 를 면마다 나눠 쌓게 되면 켠다.
- `walk_check --cloud <토픽>` 이 그 구름의 실제 Hz · 점 수를, 요약에 odom (SLAM 보정 없이) 오차도 낸다.
- 처음 잰 값 (2026-12-21, office, `--speed 0.5` 로 240 s 벽시계 = 시뮬 120 s, 각 한 번, 다른 작업으로 load 20 ~ 54): handheld_lidar 지도 오차 평균 0.10 · 최대 0.35 m (odom 0.10 / 0.34 m, 구름 6.7 Hz) ·
  handheld4 2.63 / 8.45 m (odom 2.72 / 4.41 m, 4.6 Hz · 장마다 평균 23 만 점 ≈ 카메라 2.5 대 몫) · handheld 10.8 / 20.3 m (odom 1.35 / 2.19 m).

## 구성
- engine/: RealSenseNode · 재구성 · cartographer (points 만, `odom_static`, delta cost weight 0, 넓은 검색 창, `visual_topic`) · 지도 노드. 손에 든 몸의 odom 은 점구름 ICP (srf-localization `icp_odometry`): odom → base_footprint (바닥의 x · y · yaw) → base_link (높이 · 기울기). 바퀴 몸은 바퀴 odom.
- simulator/: office 월드 (srf-simulator 의 worlds::OfficeWorld) · 렌더 · 진실 화면 · 시뮬 RealSense (realsense-srf/sim) 도 라이브러리 것 · handheld 로봇 (몸은 srf_simulator::Drone, 그 odom 은 안 쓴다) · walker.hpp (웨이포인트를 따라 걷고 손 흔들림).
- walk_check.cpp: 진실 (sim/truth) 과 map → base_footprint 를 비교한다. rgbd_slam.cpp: 걷는 사람 · 사무실 문이 길을 막지 않는지의 ctest.
- 튜닝: `configs/cartographer.yaml` (위). 매칭 점수 로그: `SRF_CARTOGRAPHER_MATCH_DEBUG=1`.

## 지금까지의 결과 (시뮬레이터, headless, 1 배속, 한 번씩)
- 70 초 걷기: 위치 오차 평균 0.53 m · 최대 1.4 m.
- 한 바퀴 290 초: 약 190 초까지 1 ~ 1.5 m 안, 220 ~ 250 초 (북쪽 방 구간) 에서 2 → 9 m 로 틀어지고 루프를 닫은 뒤에도 못 돌아온다 (평균 2.14 m · 최대 9.57 m).
- 시작이 중요하다: 매칭이 시작되기 전에 걷기 시작하면 yaw 가 처음부터 ~30° 틀어진다 → 걷기는 5 초 서 있다 출발 (`--walk-delay`).

## 이어서 할 일 (월요일)
1. 시각 오도메트리가 사실상 안 먹는다 (시뮬 영상에서 특징점 7 ~ 26 개 · 맞는 짝 0). 시뮬 텍스처 · 특징점 검출을 손봐서 `--no-visual` 과 비교한다.
2. 좁은 방 · 문을 여러 번 지나는 구간에서 depth 만으로 위치가 무너진다: 매칭 점 수 · 창 · min_score · 루프 클로저 튜닝.
3. 맵 저장 → localization 모드, Qt/web Viz 화면 확인, 실제 RealSense + Pi (실기 설정) 는 아직 안 했다.
