[English](README.md) · 한국어

# rgbd-slam

**카메라를 들고 걸으면 지도가 된다.** 손에 든 깊이 카메라 하나로 하는 SLAM이다. 바퀴도 라이다도 없다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-examples).

```mermaid
flowchart LR
  cam["카메라<br/>진짜 · 시뮬<br/>· 녹화"] --> drv["RealSense<br/>Node"]
  drv -->|구름| icp["icp_<br/>odometry"]
  drv -->|구름| rec["3D 재구성"]
  phone["묶은 폰<br/>(설정 G)"] -.->|자이로| icp
  icp -->|odom| carto["cartographer"]
  rec -->|points| carto
  carto -->|"2D 지도"| viz["웹 Viz"]
  rec -->|"3D 지도"| viz
```

| 폰이 돕는다 | 한 번 걷고 여러 번 튼다 | 길을 잃는 곳 |
|---|---|---|
| 묶어 둔 아이폰의 자이로를 쓰면 진짜 미로를 21번 되틀어 18번 맞았다. 걸음 일곱 가운데 여섯은 맞출 때도 썼던 것이다: [잰 값](#잰-값). | 녹화한 걸음을 같은 SLAM에 다시 넣어 설정 둘을 견준다. | 하얀 벽, 빠른 회전, 지나가는 사람: [아직 안 되는 것](#아직-안-되는-것). |

## 무엇이 들어 있나

손에 든 RealSense 하나로 방 · 사무실을 걸으며 SLAM 하는 시험 ws. 바퀴 · 라이다가 없다 — 움직임을 아는 것은 카메라 (depth + 색) 이고, 카메라에 묶은 아이폰의 자이로를 더할 수 있다 (설정 G).
points-map-surface 와 같은 짜임 (engine · simulator · viz/web · 스크립트) 이다. 시뮬레이터에는 견줄 몸이 더 있다 ([몸](#몸---body)).

[잰 값](#잰-값) · [아직 안 되는 것](#아직-안-되는-것)

## 시뮬레이터
```
./run-simulator.sh               # 사람이 office (30 x 18 m) 를 계속 걷는다 (창). --walk once | off, --no-visual, --speed-walk 0.6, --speed 2, --seed 42
./run-simulator-vizweb.sh        # + 웹 Viz → http://localhost:8080/ (휴대폰에서도 보려면 앞에 BIND=0.0.0.0 → 터미널에 나온 주소와 PIN 6 자리)
./tests/sim.sh                         # 창 없이 돌리고 walk_check 가 SLAM 위치 오차를 1 초마다 잰다 (기본 120 초. office 한 바퀴는 약 313 초: SECONDS_TO_WALK=320)
./tools/record.sh                      # 재생 벤치용 기록 (월드 × 몸, SLAM 없이 원재료만) → artifacts/bench/recordings/*.mcap
./tools/bench.sh configs/variants/*.yaml   # 기록 × cartographer 변형을 결정적으로 재생해 표 · CSV (artifacts/bench/results/<시각>/)
ICP_PARAMS="configs/icp_variants/icp_default.yaml configs/icp_variants/icp_lego.yaml" ./tools/bench.sh configs/variants/baseline.yaml   # ICP odom 변형까지
```

## 실기 (손에 든 RealSense)
```
./run-real.sh                    # 카메라 + 웹 Viz → http://localhost:8090/ , 화면의 시작을 누르면 5 초 뒤 SLAM 과 기록 (artifacts/real/<시각>-A.mcap)
./run-real.sh --phone            # + 카메라에 묶은 아이폰 (USB, SensorStream 앱 — libs/iphone-srf): imu/data 를 내고 기록에 담는다. SLAM 은 --variant g 일 때만 쓴다. 웹의 iPhone 패널에 상태
./run-real.sh --replay F.mcap    # 카메라 대신 기록한 걸음을 같은 SLAM · 화면으로 다시 돌린다 (한 장이 ICP → 지도 → loop 까지 끝나야 다음 장을 준다: PC 가 바빠도 결과가 같다. 끝에 [replay] COUNT)
./run-real.sh --variant b        # 견줌용 설정 B. 안 주면 A (아래 표). 녹화 이름이 <시각>-A · -B · -G.mcap, 준비 화면에도 [A] · [B] · [G]
./run-real.sh --variant g --phone   # 설정 G: B + 묶은 아이폰의 자이로. 시작하고 흔들면 폰의 각도를 찾아 쓰기 시작한다
BUILD=build ./run-real.sh --splats configs/gaussian_splatting_real.yaml   # + 색 사진으로 스플랫을 배운다 (기본 끔, GPU). 지도를 저장하면 면이 들어간 뒤 splats.ply 도 적고, 불러오면 웹 3D 지도의 Splats 로 보인다. 저장은 그때까지 배운 것을 적는다 (진행: 진단의 gaussian_splatting)
PIN=1222 ./run-real.sh           # 고정판을 고른다 (없으면 가장 새것). BUILD=build ./run-real.sh 는 직접 빌드한 것
```
| 설정 | 파일 | ICP |
|---|---|---|
| A | `configs/real.yaml` → `icp_odometry_real.yaml` | 6 자유도 + 색, 바닥이 보이면 바로 세운다 (`level_to_floor`) |
| B | `configs/real_b.yaml` → `icp_odometry_real_b.yaml` | A + 최근 장의 밝기 (`photometric`) + 벽 · 바닥의 방향 (`level_to_planes`) |
| G | `configs/real_gyro.yaml` → `icp_odometry_real_gyro.yaml` | B + 폰의 자이로 (`enable_imu_fusion`). 각도를 찾기 전 · 폰이 끊긴 동안은 B 와 같다 |

- 고정판 (`artifacts/pinned/<이름>`, git 밖): 바이너리 · 설정 · URDF · www 를 한 폴더에. 작업 트리를 고쳐도 그대로 돈다. run-real.sh 는 빌드하지 않는다.
  새로 받은 저장소에는 고정판이 없다: `./build.sh real && ./build.sh viz-web` 뒤 `BUILD=build ./run-real.sh` (librealsense2 가 있어야 한다).
- 기록에 담는 것: tf · tf_static · odom (그날 돈 SLAM 의 결과 — `--replay` 는 쓰지 않고 새로 셈한다) · 깊이 (16UC1, 2×2 를 가운데 값 하나로 줄인 424×240) · 색 (848×480, 기본은 rgb8 그대로 — `--color-encoding jpeg --jpeg-quality 90` 이면 JPEG) · 구름 · 폰의 IMU · 렌즈 값 · 빌드 커밋 · 설정 전문. 깊이 · 색 · 렌즈 값이 있으면 `--replay` 가 구름부터 다시 만든다 (옛 녹화는 담긴 구름을 쓴다).
  폰의 원래 시각 = IMU 의 stamp − diagnostics 의 `clock_offset`, 도착 시각 = mcap 의 log time.
- SLAM 패널: 지금 도는 SLAM 의 구성 (노드 · 플러그인 · 받는 값과 Hz). 지도 패널: 저장된 지도와 저장할 때의 채우기 (3D 면 · 2D 지도). [시작] 전에도 "시작 전" 으로 보이고, 고른 채우기는 다음 SLAM 들에 먹힌다 — 앱이 쥐고 있어 브라우저를 닫아도 남고, 앱을 끄면 설정 파일 값으로 돌아간다.
- 장치 없이 시험: `rgbd_slam_real_test` (ctest, 약 70 초) — 가짜 D435 · 가짜 폰으로 시작 → 끝 세 번, 카메라 빠짐 → 다시 꽂힘, 기록, 지도 저장, 재생.

### 폰이 묶인 각도 · 시각 차이 재기 (rgbd_slam_phone_align)
카메라 (ICP) 의 회전과 폰의 회전만으로 폰이 묶인 각도 (base_link → imu_link 의 rpy) 와 시각 차이를 한 번에 푼다. 어떤 각도로 묶어도 된다.
폰을 단단히 묶고, 벽 · 가구가 1 – 4 m 앞에 보이는 곳에서 **좌우 · 위아래 · 옆으로 (갸우뚱) 세 번씩, 한 번에 2 초쯤, ±25 – 30°** 로 돌린다. 이 18 초면 된다. 좌우로만 돌면 그 축 둘레의 각도를 모른다.
```
<빌드>/rgbd_slam_phone_align --server 127.0.0.1:9000                                       # 실시간: run-real.sh --phone 에서 시작을 누른 뒤 붙는다. 3 초마다 답을 내고 믿을 만하면 끝난다
<빌드>/rgbd_slam_phone_align --bag artifacts/real/F.mcap --config configs/real.yaml       # 녹화. --seconds S: 앞 S 초만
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

한 번씩만 돌려도 0.2°, 좌우로만 돌면 2.3° 빗나가고 "덜 돌렸다" 고 한다. 진짜 아이폰으로도 각도를 찾아 썼다 (2026-12-23). 참값이 없어 몇 도 빗나갔는지는 모른다. 실물 D435 녹화 셋의 ICP 떨림은 이 식에서 "안 맞는 회전" 6 – 9 % 다.

시뮬레이터에 폰을 붙이기: `rgbd_slam_simulator --phone iphone|android --phone-rpy 37,-20,65 --wave 3` — 가짜 폰이 진짜 드라이버 노드로 `imu/data` 를 낸다 (참값은 `sim/phone`). `--record` 에도 담긴다. 몸은 무엇이든 되고 `--wave` 는 손 몸만.

### 걷는 순서
시작점에 테이프를 붙이고 벽 두 개의 길이를 줄자로 재 둔다. 걸음마다 5 초 가만히 → 좌우 · 위아래 · 옆으로 세 번씩, 한 번에 2 초쯤 ±25–30° 로 크게 돌리고 시작한다 (`--phone`: 폰이 묶인 각도 · 시각 차이를 잰다).

- 설정 G: 화면의 SLAM Test 패널이 축마다 돌린 양을 보인다. 찾으면 "이제 걸으세요" 와 높은 두 음 — base_link → imu_link 를 TF 로 내고 그때부터 ICP 가 자이로를 쓴다. 30 초 안에 못 찾으면 "아이폰 없이 가는 중" 과 낮은 두 음을 내고, 찾을 때까지 다시 모은다.
- 설정 A · B: 화면에는 안내와 소리 없이 "녹화만 (SLAM 에는 안 씀)" 만 나온다. 답은 기록의 `handheld/phone_align` 에만 남고 (60 초까지) SLAM · TF 에는 안 쓴다.

나중에 다시 재려면 `rgbd_slam_phone_align --bag F.mcap --config configs/real.yaml`.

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
HEIGHT=1.3 IMU_XYZ=0,0,0.08 CALIBRATE=true ./tools/visual-real.sh artifacts/real/F.mcap     # 실물 녹화: 깊이를 숨기고 돌려 깊이 ICP 와 견준다
```
- 깊이를 쓰지 않으니 2D · 3D 지도 (cartographer · 재구성) 가 없다: `odom` 과 특징점 지도 (`map_surface` 자리, 웹 · Qt 의 3D 지도가 그린다) 만. 크기를 모르거나 잃어버리면 진단의 `visual odometry` 에 뜬다.
- 알고리즘 · 파라미터 · 잰 값 · 한계: srf-localization README 의 visual_odometry. 시뮬의 폰은 시각이 10 ms 늦고 아이폰 앱은 중력을 뺀 가속도를 낸다고 넣어 두었다 (코드 — `simulator/main.cpp`).
- `rgbd_slam_visual_replay`: 녹화 하나를 `--odometry rgb | rgb-imu | icp` 로. 렌즈 값은 녹화의 `camera/color/camera_info`, 없으면 `rgbd_slam/engine_options` 의 공장 보정값. 폰이 묶인 각도 · 시각은 `tf_static`, 없으면 `handheld/phone_align`. 채점은 `tools/visual_score.py`.
- **폰의 시각이 5 ms, 각도가 1° 만 틀려도 결과가 정해진다** (0.05 → 0.3 – 0.5 m). `tools/visual_calibrate.py` (`CALIBRATE=true`) 가 참값 없이 다듬는다: 영상과 IMU 가 가장 덜 어긋나는 값. 시뮬에서 2° · -1° · 1.5° · 4 ms 틀리게 시작해 0.4° · 0.4 ms 안으로 돌아왔다 (2026-12-23 에 적은 값). 다듬은 녹화의 숫자는 후하니, 찾은 값 (`IMU_RPY` · `IMU_LATE`) 을 다른 녹화에 넣어 확인한다.
- 실물에는 참값이 없다: `visual-real.sh` 의 숫자는 오차가 아니라 깊이 ICP 와의 차이다.

## 재생 벤치 (결정적 비교)
실시간 시뮬은 같은 seed · 같은 설정이어도 부하 · 타이밍에 따라 오차가 크게 갈린다 (2026-12-23 에 적은 값: 0.8 ~ 16 m) — 그래서 알고리즘 비교는 기록을 재생해서 한다. 부하를 안 타는 재생에서도 손에 든 카메라 하나는 자리를 잃는다: 최대 오차 9 – 45 m (2026-12-22, 세 월드 · ICP 설정 셋, [몸마다](#몸마다-시뮬레이터)).
- 기록: `rgbd_slam_simulator --record F.mcap --duration S --world W --body B` — SLAM 노드 없이 (`EngineOptions::slam = false`) 카메라 구름 · tf (터틀봇 바퀴 odom) · tf_static ·
  robot_description · sim/truth (진실, 360° 회전 구간 `spin`) · rgbd_slam/engine_options (몸 설정 JSON) 를 담는다. 카메라 하나면 색 영상 · 렌즈 값도, `--phone` 이면 imu/data · sim/phone 도.
- 재생: `rgbd_slam_replay --bag F.mcap --params-file configs/variants/X.yaml` — 엔진과 같은 노드 (`Engine`, `drivers = false`) 를 inline 실행기 · 기록 시각 시계로 돌리고
  메시지마다 끝까지 처리한다 (cartographer `loop.synchronous`, 재구성 노드의 points 를 기다린다, icp 일꾼 수 고정). 같은 파일 · 같은 yaml → 같은 RESULT (시간 칸 빼고).
- 설정: `configs/cartographer.yaml` (기본값 — `run-simulator.sh` · `sim.sh` 도 `--config configs/app.yaml` 로 같은 것을 쓴다. `run-simulator-vizweb.sh` 는 안 넘긴다: 같은 값으로 보려면 뒤에 `--config configs/app.yaml` 을 붙인다), 변형은 `configs/variants/*.yaml` 이 extends 하고 하나만 바꾼다.
- ICP odom: 라이브 시뮬은 `--config` 를 주면 몸에 맞는 파일을 쓴다 (RealSense 손 몸 = `configs/icp_odometry.yaml` 지면 분리, handheld_lidar = `configs/icp_odometry_lidar.yaml` CT-ICP, turtlebot = 바퀴 odom). 재생은 `--icp-params` 로 명시 (없으면 노드 기본값), 비교 변형은 `configs/icp_variants/`.
  몸마다 다른 값 (검색 창 · 높이 구간 · visual_topic) 은 코드 (robots/*.cpp) 에 두고 yaml 에 넣지 않는다 (yaml 이 코드보다 세서 모든 몸에 걸린다).
- 월드 seed: `--seed` 는 센서 잡음뿐 아니라 월드에 있는 물건의 겉모습 (물건 파일의 모양 · 색 가운데 어느 것인지) 도 정한다. 자리 · 문이 열린 각 · 벽은 월드 파일 (`srf-simulator/data/worlds/*.yaml`) 에 적혀 있어 seed 가 달라도 같다. 2026-12-25 전의 기록은 월드를 코드로 만들었으므로 (벽 굴곡, 문 · 퍽의 자리도 seed 가 정했다) 같은 `s42` 라도 새 기록과 월드가 다르다.
- 실물 흉내 (2026-12-22 실물 D435 녹화로 맞춤): 깊이 424×240 · 구름은 오는 장마다 (30 Hz), 깊이 잡음 (realsense-srf README 의 Simulator), 손 몸의 흔들림 (simulator/robots/hand_tremor.hpp — 위치 · 기울기 · 방향,
  `--seed` 를 따른다), 돌 때 빨라졌다 느려지는 것 (walker.hpp `surge`). `--no-noise` 면 깊이 잡음과 손 흔들림이 꺼진다. sim/truth 는 흔들린 몸의 x · y · z · yaw · roll · pitch 다. 그 전의 기록과 난이도가 달라 숫자를 바로 견주지 않는다.
- 교실 (`--world classroom`): 실물 녹화 (2026-12-22, 171532 · 172113 · 181941 · 182236) 의 길을 옮긴 11 × 17 m 방 한 바퀴 60 m — 0.67 m/s, 카메라 아래로 20° (`--tilt-deg` 로 바꾼다), 화이트보드 벽을 1 m 옆에 두고 14 m 지난다. `--walk once --duration 118` 이면 한 바퀴다.
- 색 화각 밖의 점: `--allow-no-texture-points` 면 깊이 화각 (90°) 전부를 구름에 담는다 (rgb 0 = 색 없음). 기록 하나로 있고 없고를 견줄 수 있다. 실기는 `configs/realsense_real.yaml` 의 `pointcloud.allow_no_texture_points` (기본 끔).
- 월드 파일: `configs/simulator/worlds/*.yaml` 에 월드의 물건과 몸의 출발 자리 · 높이가 있다. `--world 파일.yaml` 이면 다른 파일. 손으로 또는 `srf_simulator_editor 파일.yaml` 로 고친다. 길은 simulator/routes.hpp 에 있다: 출발 자리나 벽을 옮기면 `rgbd_slam` 시험을 돌린다 (모든 길을 걸어 본다). 이름이 다른 파일에는 길이 없어 서 있는다.
- 월드 (`--world office | coworking | maze | classroom`) 마다 길 (simulator/routes.hpp): 루프가 닫히고 제자리 360° (천천히 · 빠르게) · 좌우 둘러보기 · 뒤돌아 되걷기가 든다.

## 몸 (`--body`)
| 몸 | 센서 | odom | 구름 (SLAM 입력) |
|---|---|---|---|
| handheld | RealSense 하나 (앞, 10° 아래 — classroom 은 20°, `--tilt-deg`) | ICP | camera/depth/color/points |
| handheld2 | RealSense 둘 (앞 + 왼쪽 60°, 같은 순간 — 10 Hz) | ICP | merged/pointcloud (point_cloud_merge) |
| handheld4 | RealSense 넷 (0 · 90 · 180 · 270° = 360° depth 고리, 같은 순간 — 넷이면 30/5 = 6 Hz) | ICP | merged/pointcloud |
| handheld_lidar | 3D 라이다 하나 (Livox Mid-360 꼴: 360° × -7 ~ 52°, 10 Hz · 2 만 광선, 1.42 m 에 앞으로 30°) | ICP | livox/lidar (재구성 없이 cartographer 로 바로) |
| turtlebot | RealSense 하나 (0.3 m 높이) | 바퀴 + 자이로 | camera/depth/color/points |
| turtlebot2 | RealSense 앞뒤 둘 (0.3 m, 번갈아 — 15 Hz 씩) | 바퀴 + 자이로 | merged/pointcloud (바퀴 odom 으로 움직임 보정) |

- 3D 라이다는 srf-simulator 의 `sensors/lidar_3d.hpp` (`SimulatedLidar3d` 플러그인): 월드 물리 형상 (MuJoCo) 에 광선 (`RaySnapshot::rays` = mj_multiRay), 걸음 (10 ms) 마다 그 자세에서 쏴 장 안의 움직임이 번진다.
  필드 x · y · z · intensity · time (장 시작에서 지난 초 — velodyne/rslidar 와 같은 이름, 움직임 보정용 — ICP 의 `continuous_time` 이 쓴다). intensity 는 0 (형상에 반사율이 없다).
  무늬 `--lidar-pattern nonrepetitive` (기본: 한 장에 한 바퀴 + 높이 황금비 수열, 장마다 방위를 비켜 오래 볼수록 촘촘) · `rings` (`--lidar-rings 32` 줄 회전형), `--lidar-rays 20000`.
- handheld_lidar 는 3D 표면 (map_surface) 이 없다: TSDF 가 카메라처럼 앞 (z > 0) 만 넣는다 — 360° 를 면마다 나눠 쌓게 되면 켠다.
- `walk_check --cloud <토픽>` 이 그 구름의 실제 Hz · 점 수를, 요약에 odom (SLAM 보정 없이) 오차도 낸다.
- 몸마다의 오차: [잰 값](#몸마다-시뮬레이터).

## 구성
- engine/: RealSenseNode · 재구성 · cartographer (points 만, delta cost weight 0, `visual_topic`) · 지도 노드. 손에 든 몸의 odom 은 점구름 ICP (srf-localization `icp_odometry`): odom → base_footprint (바닥의 x · y · yaw) → base_link (높이 · 기울기). 바퀴 몸은 바퀴 odom.
  cartographer 가 찾는 창은 몸마다: 손 카메라 0.1 m · 6°, 터틀봇 0.2 m · 20°, 3D 라이다 0.5 m · 29°. 실기는 장마다 지도에 맞추지 않고 loop 에서만 고친다 (`configs/cartographer_real.yaml`).
- simulator/: 월드 · 렌더 · 진실 화면 (srf-simulator) 과 시뮬 RealSense (realsense-srf/simulator) 는 라이브러리 것. 여기 것은 robots/ (몸) · walker.hpp (웨이포인트를 따라 걷는 사람) · routes.hpp (월드마다의 길) · main.cpp (짜 맞추기).
- real/: 실기 앱 (real_app.cpp) · 바닥 재기 (floor_pose.hpp) · 가짜 카메라 (시험용).
- tests/walk_check.cpp: 진실 (sim/truth) 과 map → base_footprint 를 비교한다. tests/merge_check.cpp: 카메라 둘을 합친 구름이 서로 맞는지.
- tests/rgbd_slam.cpp · tests/phone_align_test.cpp: ctest `rgbd_slam` — 걷는 사람, 손 흔들림, 문 · 가구가 길을 막지 않는지, 바닥 재기, 폰의 각도 찾기.
- 튜닝: `configs/cartographer.yaml` (위). 매칭 점수 로그: `SRF_CARTOGRAPHER_MATCH_DEBUG=1`.
- 빌드: `./build.sh [simulator|viz-web|real|tests|replay]`. 실행 스크립트가 먼저 부른다 (run-real.sh 만 빼고).

## 잰 값
노트북에서 쟀다. 라즈베리파이 같은 작은 컴퓨터에서는 아직 안 쟀다.

### 진짜 카메라: 미로 (2026-12-23)
D435 를 손에 들고 380 × 440 cm 미로 (말로 들은 크기 — 줄자로는 아직 안 쟀다) 를 걸은 녹화 7 개를, 설정 G 로 칸 크기를 조금씩 바꿔 3 번씩 재생했다 (loop 까지).
성공 = 미로 모양에 견준 방향 오차 최대 5° 안 · 자리 오차 최대 30 cm 안.

| | 성공 | 방향 최대: 가운데 · 최악 | 자리 최대: 가운데 · 최악 |
|---|---|---|---|
| G, 자이로 영점을 묶음 (지금 설정) | 18 / 21 | 3.3° · 7.5° | 16 · 48 cm |
| G, 영점을 배움 (전 설정) | 13 / 21 | 4.0° · 10.7° | 25 · 49 cm |

- 지금 설정의 실패 셋은 모두 한 녹화다. 늘어난 성공 다섯 가운데 셋은 다른 녹화 하나가 30 cm 줄을 겨우 넘나든 것이라 그대로 믿지 않는다.
- 7 녹화 중 6 개는 자이로를 맞출 때 이미 본 것이다.
- A · B 는 이 기준으로 안 쟀다. 같은 날의 미로 녹화 7 개 (하나는 위와 다르다) 를 한 번씩 재생했을 때 네 변을 못 잴 만큼 무너진 것: A 2 개, B 1 개, G (영점을 배움) 0 개.

### 시뮬레이터: 같은 미로 (2026-12-23, 씨 8 개씩)
기준은 위와 같고, 참 자세와 견줬다.

| 길 | 설정 | 성공 | 자리 최대: 가운데 (최악) | 방향 최대: 가운데 (최악) |
|---|---|---|---|---|
| 미로 안만 | A | 8 / 8 | 6.1 (8.5) cm | 1.4 (2.2)° |
| 미로 안만 | G | 8 / 8 | 5.9 (8.5) cm | 1.0 (2.1)° |
| 바깥에서 안으로 | A | 0 / 8 | 674 (867) cm | 25.5 (39.4)° |
| 바깥에서 안으로 | G | 7 / 8 | 17.6 (33.1) cm | 1.7 (4.1)° |

시뮬은 진짜보다 쉽다: 미로 안 길의 벽 퍼짐이 진짜 4.3 – 5.8 cm, 시뮬 2.1 – 2.3 cm.

### 몸마다 (시뮬레이터)
지도 오차 평균 / 최대 (m). 2026-12-22, 씨 42, 한 번씩 재생, `variants/baseline.yaml` + 그 몸의 ICP 파일. 그 뒤 시뮬 (깊이 잡음 · 손 흔들림 · 벽 굴곡) 과 찾는 창이 바뀌어 지금 값은 다르다 — 몸끼리의 차이만 본다.

| 몸 | office | coworking | maze |
|---|---|---|---|
| handheld | 6.87 / 37.9 | 14.4 / 28.6 | 8.88 / 17.7 |
| handheld2 | – | 6.69 / 14.3 | – |
| handheld4 | 10.3 / 26.4 | 1.36 / 3.06 | 0.09 / 0.31 |
| handheld_lidar | 0.08 / 0.43 | 0.11 / 0.43 | – |
| turtlebot | 2.79 / 10.7 | 2.99 / 9.72 | 0.27 / 0.64 |
| turtlebot2 | – | 0.45 / 0.90 | – |

– = 안 쟀다. 손에 든 카메라 하나는 세 월드 모두에서 자리를 잃었다.

## 아직 안 되는 것
- **흰 벽 하나만 화면에 가득한 채 (0.35 – 1.1 m 앞) 80 °/s 쯤으로 돌면** 자이로 없이는 무너진다 (2026-12-23, 진짜 녹화 셋. 사람이 가려 깊이가 거의 빈 녹화 하나도 그랬다). 자이로를 쓴 G 는 네 녹화 모두 안 무너졌다.
- **사람이 카메라 쪽으로 걸어오면** 자리가 끌려간다: 자이로 없이 진짜 녹화에서 최대 1.5 m. 자이로를 켠 진짜 녹화로는 얼마인지 안 쟀다. 거르는 것은 아직 없다.
- 닮은 다른 곳을 같은 곳으로 잘못 잇는 것을 막는 두 검사 (`loop.visual_confirm` · `loop.visual_robust_kernel`) 는 기본으로 꺼져 있다. 닮은 복도의 녹화가 없어 못 쟀다.
- 높이가 0.5 m 넘게 틀어지면 바닥이 다시 보여도 안 돌아온다.
- 미로를 줄자로 재지 않아, 짧은 변이 5 cm 쯤 짧게 나오는 까닭을 모른다.
