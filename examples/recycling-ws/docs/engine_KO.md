[English](engine.md) · 한국어

# 엔진 (engine/) — 빌드 · 실행 · 노드 짜임

[문서 차례](README_KO.md) · 미션 흐름: [mission.md](mission_KO.md) · 장치 준비: [setup.md](setup_KO.md) · 주소: [network.md](network_KO.md).

엔진은 **로봇 한 대를 움직이는 모든 노드를 프로세스 하나로 짜는** C++ 코드다 (`engine/engine.cpp` 의 `Engine` 클래스).
목표는 "시뮬레이터에서 도는 코드가 진짜 로봇에서도 그대로 돈다" 이다. 그래서 진짜 로봇의 실행 파일 (`srf_recycling_ws_real`) 과 시뮬레이터 (`srf_recycling_ws_simulator`) 가 **같은 `Engine`** 을 쓰고, 끼우는 장치 구현 (OpenCR · 라이다 · 카메라) 만 다르다.
노드, 토픽, 서비스, 액션은 SRF (`../../libs/srf-engine`) 의 것이다. ROS 없이 ROS 2 와 같은 개념을 구현한 우리 로봇 프레임워크다.

---

## 1. 한눈에

```mermaid
flowchart TB
  subgraph HW["장치 (진짜 ↔ 시뮬레이터를 바꿔 끼운다)"]
    OCR["OpenCR<br/>바퀴 · 팔 · IMU · 버저"]
    LDS["LDS-03 라이다"]
    RS["손목 RealSense D435"]
  end
  subgraph IO["Sensor / 제어 층"]
    SM["DeviceManager<br/>imu · scan · camera"]
    CM["DeviceManager (제어) + controller"]
  end
  subgraph EST["자기 위치 · 지도"]
    EKF["ekf_filter_node"]
    CART["cartographer_node"]
    MAP["map_server · map_saver · map_marker · map_catalog"]
  end
  subgraph NAV["주행 (Nav2 구현)"]
    N2["costmap · planner · controller · behavior · bt_navigator · explore"]
    NC["nav_cell_planner"]
  end
  subgraph ARM["팔"]
    MV["moveit_planner · moveit_executor · move_group"]
    SV["arm_servo"]
    JM["joint_state_mux"]
  end
  subgraph APP["분리수거"]
    MM["mission_manager"]
    VP["vla_pilot"]
  end
  OD["object-detector<br/>(PC 프로그램)"]
  SAFE["twist_mux → velocity_smoother → collision_monitor"]
  SRV["검출 서버 · VLA 서버 (HTTP, 따로 도는 프로세스)"]
  VIZ["viz (브라우저) — peer 9000"]

  OCR & LDS & RS --> SM
  CM <--> OCR
  SM --> EKF & CART & VP & MM
  RS -- "peer 9000" --> OD -- "seen · shapes · 마커" --> MM
  EKF --> CART --> MAP
  MM & NC --> N2 --> SAFE --> CM
  MM --> MV --> JM --> CM
  MM --> SV --> JM
  MM --> VP
  OD & VP -. HTTP .-> SRV
  VIZ <--> MM
```

---

## 2. 빌드

빌드는 모두 `build.sh` 하나로 한다. 경로는 `paths.sh` 가 정한다 — macOS 는 `build-mac/` (`../../libs/srf/build-mac`), Linux (Pi · PC) 는 `build/` (`../../libs/srf/build`). 저장소의 `build/` 에 Linux (Docker) 의 CMake 캐시가 들어 있을 수 있어서 macOS 는 빌드 폴더를 따로 쓴다.

| 명령 | 만드는 것 | 어디서 |
|---|---|---|
| `./build.sh` | Pi: 로봇 + `srf` 명령 · PC/Mac: 로봇 + `srf` 명령 + 시뮬레이터 + viz-web | 모두 |
| `./build.sh robot` | `srf_recycling_ws_real` (진짜 로봇 엔진) | 모두 |
| `./build.sh data-engine` | `robot` 과 같다 — 데이터 모으기는 같은 실행 파일에 `--profile data-maker` 를 준다 | 모두 |
| `./build.sh simulator` | `srf_recycling_ws_simulator` · `_object_detector` · `_cartographer` · `_slam_trial` · `_snapshot` · `_dataset` · `_vla_demos` · `_data_maker` | PC · Mac (Qt6 필요) |
| `./build.sh data-maker` | `srf_recycling_ws_data_maker` 만 | PC · Mac (Qt6 필요) |
| `./build.sh tests` | `srf_engine_tests` · `srf_simulator_tests` · `srf_bag_tests` · `srf_recycling_ws_tests` | 모두 |
| `./build.sh viz-web` | `srf_recycling_ws_viz_web` | PC · Mac |
| `./build.sh tools` | `srf` 명령 (`srf bag` · `srf topic`) | 모두 |

- 환경 변수: `SRF_RECYCLING_WS_JOBS` (나란히 돌릴 수, Pi 기본 2), `SRF_RECYCLING_WS_PULL=1` (빌드 전에 `git pull --ff-only`), `SRF_RECYCLING_WS_REALSENSE_ROOT` (librealsense2 를 깐 자리).
- CMake 4.x 면 `build.sh` 가 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` 를 붙인다 (옛 의존 라이브러리의 `cmake_minimum_required` 가 실패하지 않게).
- `CMakeLists.txt` 는 `../../libs/srf-engine` 을 하위 프로젝트로 끌어와 `srf_engine::srf_engine` 을 만든다. **RealSense** 는 librealsense2 와 libjpeg 를 둘 다 찾았을 때만 들어간다 (`SRF_RECYCLING_WS_HAS_REALSENSE`). 없으면 카메라 없이 빌드되고 돌 때도 카메라가 꺼져 있다 (`real/run.cpp`).
- **ROS 2 bridge** 는 골라서 쓴다: `-DSRF_RECYCLING_WS_WITH_ROS2=ON` 으로 빌드했을 때만 `--ros2` 가 된다.
- 기본 경로는 실행 파일에 박힌다 (`CMakeLists.txt` 의 `target_compile_definitions`): URDF · SRDF · `artifacts/` 뿌리.
- 시뮬레이터와 데이터 도구는 Linux ARM (Pi) 에서 빌드하지 않는다.

### Pi 로 크로스 빌드하고 배포하기 (`tools/cross/`)

Pi (`pak`, Ubuntu 26.04 arm64) 에서 바로 빌드하면 느려서, PC (x86) 의 Docker 안에서 크로스 컴파일하고 실행 파일만 올린다.

| 스크립트 | 하는 일 |
|---|---|
| `tools/cross/build-pi.sh` | Docker 이미지 (`Dockerfile`, Ubuntu 26.04 + aarch64 도구 `aarch64.cmake`) 안에서 `./build.sh robot && ./build.sh tools` 를 돌린다 → `build-aarch64/srf_recycling_ws_real.stripped`. librealsense2 는 Pi 의 `/usr/local` (소스로 빌드한 것) 에서 `~/.cache/srf-cross/pi` 로 한 번 가져온다 |
| `tools/cross/deploy-pi.sh` | 실행 파일 · `srf` · `configs/robots` · `artifacts/srf_recycling_ws/maps` (있으면 덮어쓰지 않는다) · `artifacts/srf_recycling_ws/configs` (Pi 의 것이 더 새것이면 덮어쓰지 않는다) 와 `run.sh` 를 `PI_HOST:PI_ROOT/examples/recycling-ws/` 로 복사한다 |
| `tools/cross/ship-pak.sh [ref]` | 커밋된 코드 (기본 `origin/main`) 를 따로 꺼내 → 크로스 빌드 → 배포 → Pi 의 엔진을 다시 켜고 로그에 `ObjectDetector: ready` 가 나오기를 기다린다. 그 노드는 이제 PC 에서 돌기 때문에 엔진이 떠도 스크립트는 "엔진이 안 떴다" 로 끝난다 — `artifacts/logs/engine.log` 를 직접 본다 |

- 기본값: `PI_HOST=pak`, `PI_ROOT=/home/pak/srf-robot`. 컨테이너 안에서 소스를 `PI_ROOT` 경로에 붙이므로, 실행 파일에 박힌 기본 경로가 Pi 에서도 맞는다.
- Pi 의 `run.sh` 는 `SRF_RECYCLING_WS_ARTIFACTS_DIR` (`$PWD/artifacts`) 를 정하고 `./build/srf_recycling_ws_real --config artifacts/<App 이름>/configs/app.yaml "$@"` 를 돌린다.

---

## 3. 실행

### 진짜 로봇 — `srf_recycling_ws_real`

`real/main.cpp` → `run_engine(argc, argv, "full")` (`real/run.cpp`). 차례:

1. 인자와 환경 변수를 읽는다 (인자 > 환경 변수 > 기본값).
2. `srf_engine::Context` 를 만든다: executor 스레드 10 개, 진짜 시계 (`SystemTimeSource`), peer 네트워크 `0.0.0.0:9000`.
3. (고르면) `--record` 녹화와 `--ros2` bridge 를 **노드보다 먼저** 켠다 — 노드를 만드는 동안 나오는 latched 토픽 (`map` · `tf_static`) 도 잡히게.
4. 장치를 만든다: `OpenCrHardware` · `Lds03Hardware` · `RealSenseHardware`.
5. `Engine` 을 만들고 `start()` → Ctrl+C (SIGINT/SIGTERM) 까지 10 ms 마다 `log_status()` 를 부른다 (5 s 마다 SLAM · EKF 상태를 찍는다).

| 인자 | 환경 변수 | 기본 | 뜻 |
|---|---|---|---|
| `--opencr PORT` | `OPENCR_PORT` | `/dev/opencr` | OpenCR 시리얼 |
| `--lidar PORT` | `LIDAR_PORT` | `/dev/tb3_lidar`, 없으면 `/dev/ttyUSB0` | LDS-03 시리얼 (SLAM 센서에 라이다가 있을 때만 쓴다) |
| — | `SRF_RECYCLING_WS_SLAM_SENSORS` | `camera` | `camera` · `lidar` · `lidar+camera`. `camera` 면 라이다 노드와 충돌 감시가 꺼진다 |
| — | `SRF_RECYCLING_WS_SLAM_REMOTE=1` | 끔 | cartographer 를 여기가 아니라 PC 에서 돌린다 (`./run-cartographer.sh`) |
| `--config APP_YAML` | — | 없음 | App 설정 파일 (카메라 값, 메시 경로). Pi 의 `run.sh` 가 넘긴다 |
| `--urdf PATH` | — | 빌드할 때 박힌 것 | 로봇 모델 |
| — | `SRF_ROBOT_NAME` | `srf_recycling_ws` | App 이름 = `artifacts/` 아래 폴더 이름 |
| — | `SRF_VIZ_SERVER` | 없음 | `host:9100` — 로봇이 스스로 그 viz-web 에 붙는다 |
| `--port N` | `SRF_RECYCLING_WS_SERVER_PORT` | 9000 | viz 가 붙는 peer 포트 (0 = 끔) |
| `--maps DIR` | `SRF_RECYCLING_WS_MAPS_DIR` | `artifacts/srf_recycling_ws/maps` | 지도 폴더 |
| `--map NAME` | — | 마지막 지도 (`maps/map.json`) | 켤 때 여는 지도 |
| `--slam` | — | 끔 (`idle`) | cartographer 를 `mapping` 으로 돌린다 |
| `--no-lidar` · `--no-camera` | `SRF_RECYCLING_WS_CAMERA=0` | 켬 | 장치를 끈다 |
| `--profile full\|data-maker` | `SRF_RECYCLING_WS_PROFILE` | `full` | 노드 묶음 (아래) |
| `--disable` · `--enable` 이름,… | `SRF_RECYCLING_WS_DISABLE` · `_ENABLE` | — | `lidar camera slam map nav2 collision moveit arm status system_agent robot_state_publisher` 가운데 끄고 켠다 (켜기가 마지막에 적용된다) |
| `--scan-topic` · `--imu-topic` | `SRF_RECYCLING_WS_SCAN_TOPIC` · `_IMU_TOPIC` | `scan` · `imu` | 센서 토픽 이름 |
| `--scan-rate` · `--imu-rate` | — | 10 · 50 Hz | 센서를 읽는 빠르기 |
| `--camera-width/height` | — | 640×360 | D435 깊이 스트림 |
| `--camera-color-width/height` | — | 640×360 | D435 색 스트림 (검출기 입력, 16:9) |
| `--camera-fps` | — | 30 | 두 스트림이 같이 쓴다 |
| `--camera-rate` · `--camera-depth-rate` | `SRF_RECYCLING_WS_CAMERA_RATE` · `_DEPTH_RATE` | 60 · 30 Hz | 새 프레임을 보는 빠르기 · 깊이를 내는 한도 |
| `--camera-quality` · `--camera-color-decimation` · `--camera-depth-decimation` | — | 70 · 1 · 1 | JPEG 품질 · 줄이는 배수 |
| `--camera-serial` | `SRF_RECYCLING_WS_CAMERA_SERIAL` | 첫 장치 | D435 가 여러 대일 때 |
| `--executor-threads N` | `SRF_RECYCLING_WS_EXECUTOR_THREADS` | 10 | 0–64 |
| `--config APP_YAML` 의 `network` 절 | — | `configs/app.yaml` 의 `security: false` | 누가 붙을 수 있나: `security` · `secret_key_file` · `clients` · `servers` ([srf-engine](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md#5-보안)). **`security: true` 를 적지 않으면 보안은 꺼져 있다: 그 줄이나 그 파일이 없으면 같은 네트워크의 누구나 붙어 명령할 수 있다** |
| `--no-announce` | `SRF_RECYCLING_WS_ANNOUNCE=0` | 알림 | UDP 9099 로 주소를 알리지 않는다 (`srf discover` 에 안 보인다) |
| `--record PATH` | — | — | 모든 토픽을 MCAP 으로 녹화 (`srf bag info/play`) |
| `--ros2` · `--ros2-namespace NS` | `SRF_RECYCLING_WS_ROS2` · `_ROS2_NAMESPACE` | 끔 | ROS 2 bridge (ROS 의 `/cmd_vel` 은 `cmd_vel_teleop` 으로 들어온다) |
| — | `SRF_RECYCLING_WS_ARTIFACTS_DIR` | 빌드할 때 박힌 `artifacts/` | App 폴더들의 뿌리 (`<뿌리>/<App 이름>/{configs,maps,schedule}`) |
| — | `SRF_RECYCLING_WS_CONFIG_DIR` · `_CALIBRATION_DIR` · `_POLICY_DIR` | App 폴더 안 | 설정 자리를 하나씩 |

모르는 인자가 있으면 엔진은 쓰는 법을 찍고 종료 코드 2 로 멈춘다.

- peer 네트워크: viz 의 teleop 은 `cmd_vel` 로 보내지만 로봇은 `cmd_vel_teleop` 으로 받는다 (`receive_remap`). 느린 Wi-Fi 에서 큰 카메라 프레임이 명령을 막지 않게, 32 KiB 넘는 메시지는 쪼개고 보내기 버퍼는 128 KiB 다 (`real/run.cpp`).
- 진짜 로봇은 켤 때 **마지막 지도와 자리에서 이어 간다** (`map_restore = map_and_pose`, 파일 `artifacts/srf_recycling_ws/maps/map.json`). `--slam` 이면 그러지 않는다.
- 끄기: Pi 에서 `./stop-real.sh` — `build/srf_recycling_ws_real` (과 `_data_engine`) 에 SIGINT 를 보내고, 5 s 안에 안 끝나면 SIGKILL.

### data-maker 프로필

학습 데이터를 모을 때 필요한 가장 작은 묶음이다. `--profile data-maker` 는 라이다 · SLAM · 지도 · Nav2 · 충돌 감시 · MoveIt · 자원 감시를 끄고 바퀴 · 팔 · 카메라 · 로봇 상태 · TF 만 둔다 (`real/run.cpp`). `data-maker/engines/engine-pi/main.cpp` 는 `data-maker` 를 기본 프로필로 같은 함수를 부르는 실행 파일 (`srf_recycling_ws_data_engine`) 이다.

### 시뮬레이터 — `srf_recycling_ws_simulator`

`./run-simulator.sh` (먼저 `./build.sh simulator`). `simulator/main.cpp` 가 드라이버 저장소의 가짜 장치 (`SimulatedOpenCrHardware` · `SimulatedLdsHardware` · `SimulatedRealSenseHardware`) 를 **같은 `Engine`** 에 끼운다. 엔진 쪽에서 진짜 로봇과 다른 것은 이것뿐이다.

| | 진짜 로봇 (`real/run.cpp`) | 시뮬레이터 (`simulator/main.cpp`) |
|---|---|---|
| 시계 | `SystemTimeSource` | `SimulatedTimeSource` (세상의 걸음이 시간을 민다 · 배속) |
| 지도 이어받기 | `map_and_pose` (지도 + 자리) | `map` (자리는 start 마커에서), 기본 지도 `recycling_facility` |
| 설정 파일 | `real_*` | `sim_*` (그리퍼 가림 · 검출 거르기 · VLA 보정) |

### 물체 검출기 — `srf_recycling_ws_object_detector` (PC)

`./run-object-detector.sh [--server HOST:PORT]`. viz 처럼 로봇에 붙어 (기본 `127.0.0.1:9000`, 시뮬레이터) 깊이 그림으로 장면을 3D 로 다시 만들고, 검출 서버에 종류를 묻고, 물체 마커를 지도에 올린다. **이것이 없으면 분리수거 미션은 아무것도 못 찾는다.** 자기 창이 있다 (`--headless` 로 끔).

- 진짜 로봇이면 viz-web 을 거친다: `--server 127.0.0.1:9100`. 그러면 로봇이 PC 로 그림을 한 번만 보낸다.
- 검출 서버는 `--detect-url` 이나 `SRF_RECYCLING_WS_DETECT_URL` (기본 `http://127.0.0.1:8768/detect`).
- `--sim` 이면 답을 진짜 로봇처럼 만든다: 0.55 s 늦고, 물품의 30 % 를 놓치고, 8 % 는 다른 종류로 바뀐다.

---

## 4. 장치 → 센서 / 제어 층

장치 클래스는 **물리 연결만** 맡고, 센서 층이 토픽을 내고 제어 층이 명령을 쓴다. 그래서 장치 구현만 바꾸면 진짜 로봇과 시뮬레이터가 바뀐다.

장치와 그 노드는 저마다의 드라이버 저장소에 있고, `srf` 옆에 submodule 로 들어온다 (`../../libs/opencr-srf`, `../../libs/lds03-srf`, `../../libs/realsense-srf`; CMake target `opencr_srf::opencr_srf`, `lds03_srf::lds03_srf`, `realsense_srf::realsense_srf` + librealsense2 가 있으면 `realsense_srf::hardware`). 드라이버마다 같은 인터페이스의 가짜 장치도 들어 있다 (`simulator/` 폴더).

| 인터페이스 | 진짜 구현 | 논리 층 | 하는 일 |
|---|---|---|---|
| `opencr_srf::OpenCrBaseHardware` | `OpenCrHardware` | `OpenCrControl` · `OpenCrImuSensor` (opencr-srf) · `robot_status` (여기) | 바퀴 속도 · 팔 위치 명령, 바퀴 · 팔 상태, IMU, 버저 |
| `lds03_srf::LdsBaseHardware` | `Lds03Hardware` | `Lds03Sensor` | 360 줄기 `LaserScan` |
| `realsense_srf::RealSenseBaseHardware` | `RealSenseHardware` | `RealSenseSensor` | 색 (JPEG) · 깊이 (16UC1 mm) |

### OpenCR (`OpenCrHardware`)

- USB 시리얼 115200, 한 줄짜리 ASCII 규약 (펌웨어 쪽: [opencr-srf/firmware/README.md](https://github.com/dooboostore-robotics/opencr-srf/blob/main/firmware/README_KO.md)).
  - 보내기: `C,<left>,<right>` (바퀴 rad/s, 20 ms 마다) · `A,<j1>,<j2>,<j3>,<j4>,<gripper m>` (빈칸 = 그대로) · `AT,…` (팔 토크) · `AR,…` (팔 다시 켜기) · `B,<Hz>,<ms>` (버저).
  - 받기: `S` (바퀴 위치 · 속도 · 전류 · 온도 · 배터리) · `I` (IMU) · `M` (팔 위치 · 속도 · 전류 · 온도) · `F` (팔 오류) · `E` (바퀴 오류). 모르는 줄은 버린다.
- 읽기 스레드가 포트를 따로 열고, 끊기면 1 s 마다 다시 연다.
- `Twist` → 바퀴 속도 역기구학 (바퀴 반지름 0.033 m · 바퀴 사이 0.287 m, 바퀴 한계 7.8 rad/s, 왼쪽 / 오른쪽 부호 −1 — `real/run.cpp`).
- 바퀴 명령이 0.5 s 동안 없으면 0 을 보낸다 (펌웨어의 감시와 따로 두는 확인).
- 팔 목표는 300 ms 마다 다시 보낸다. `A` 줄이 끊기면 펌웨어가 목표를 "지금 자세 지키기" 로 바꾸는데, 그러면 무게로 처진 자세가 새 목표가 되어 팔이 계속 내려앉는다.
- 토크를 켜거나 끌 때, controller 가 들고 있던 옛 팔 명령은 버린다 (`StaleArmCommand`) — 토크를 켜면 팔이 그 자리에서 굳어야지 옛 자세로 튀면 안 된다.
- 자이로 치우침 보정 (`GyroBias`): 바퀴가 0.5 s 넘게 서 있으면 자이로 값을 천천히 따라가 그만큼 뺀다. 펌웨어가 켤 때 한 번 잰 값이 틀리면 서 있어도 방향이 계속 흐른다.
- `OpenCrControl` 은 상태를 내보낸다 (`wheel_*/position·velocity`, `joint1~4 · gripper_*/position·velocity·effort`). 팔 명령은 controller 가 첫 값을 쓸 때까지 NaN 이라, **켤 때 팔이 0 자세로 튀지 않는다**. 팔 명령은 50 ms 마다 나가고, 바퀴의 `C` 줄과 팔 유지는 둘 다 `write` 끝의 `tick()` 한 곳에서 보낸다.

### LDS-03 (`Lds03Hardware`)

- 230400 baud, 시작 명령 `AA 55 F0 0F`. USB2LDS 는 DTR 을 내려야 데이터를 보낸다.
- 패킷 checksum 을 보고 한 바퀴를 360 줄기로 모은다 (거리 0.05–12 m). 각도 방향은 뒤집는다 (`reverse`).
- 로봇 몸에 맞은 점은 뺀다 (base_link 에서 x −0.21–0.075, y ±0.17 상자 안, 라이다는 x = 0.060 에 달려 있다).
- 내는 프레임은 `base_scan`; 1 s 넘게 scan 이 없으면 끊긴 것으로 친다.

### RealSense D435 (`RealSenseHardware`)

- 손목 (link5 받침) 에 단 D435. librealsense2 로 색 RGB8 · 깊이 Z16 을 받는다. 돌 때의 기본은 둘 다 640×360 @ 30 fps (`real/run.cpp`).
- 작업 스레드가 색은 JPEG 로, 깊이는 16UC1 (mm) 로 미리 만들어 두고, 센서 층은 가장 새것을 복사만 한다 (쓰는 쪽 스레드에서 인코딩하지 않는다).
- 프레임의 시각은 찍은 때다 — 그래야 그림이 그때의 팔 자세 (TF) 와 맞는다.
- `RealSenseSensor` 는 `camera/color/image_raw` (`camera_color_optical_frame`) · `camera/depth/image_rect_raw` (`camera_depth_optical_frame`) 를 내고, 1 s 마다 `diagnostics` 에 상태 (`RealSense D435`) 를 올린다.
- 깊이 → 색 맞추기 함수 `realsense_srf/align_depth.hpp` (realsense-srf) 는 `depth_processor` 와 시뮬레이터 도구가 쓴다.

### 파이카메라

앞 파이카메라는 URDF 에 자리만 있다 (`pi_camera_link`). **엔진에는 파이카메라 드라이버도 토픽도 없다** (데이터 도구 `simulator/tools/dataset.cpp --sensor picam` 만 쓴다).

---

## 5. 노드 목록

괄호가 없는 이름은 SRF 노드 이름이다. `EngineOptions` 의 `enable_*` 로 켜고 끈다 (`engine/engine.hpp`).

| 노드 | 어디 것 | 켜는 것 | 하는 일 |
|---|---|---|---|
| (DeviceManager, 센서) | srf | 항상 | IMU 50 Hz · 라이다 10 Hz · 카메라 60 Hz 로 읽는다 → `imu` · `scan` · `camera/*` |
| (DeviceManager, 제어) | srf | 항상 | 장치 읽기 / 쓰기 50 Hz + controller 100 Hz |
| `joint_state_broadcaster` · `diff_drive_controller` (+ 팔: `joint_trajectory_controller` · `arm_command_controller`) | srf | 항상 | 제어 루프에 붙는 노드들 |
| `opencr` · `lds03` · `realsense` | 드라이버 저장소 | 항상 · SLAM 센서에 라이다 · `camera` | 장치: 센서, 제어, `diagnostics` |
| `depth_processor` | realsense-srf | `camera` | 손목 깊이를 다듬는다 → `camera/depth/image_rect_raw/process` |
| `robot_status` | `engine/nodes/status/` | `status` | OpenCR · 라이다 진단, `arm_status`, 팔 토크 · 멈춤 · 되돌리기, 버저 · 멜로디. 켤 때 팔 토크를 켠다 (팔이 무게로 떨어지지 않게) |
| `diagnostics` | srf-system-agent | `system_agent` | 이 컴퓨터의 CPU · RAM · GPU → `diagnostics` (1 s) |
| `robot_state_publisher` | srf-tf | `robot_state_publisher` | URDF → TF |
| `ekf_filter_node` | srf-localization | 항상 | 바퀴의 선속도 · 각속도 + IMU 자이로 → `odom → base_footprint` TF (50 Hz) |
| `cartographer_node` | srf-cartographer | `map` | 손목 깊이 (또는 라이다) 를 지도에 맞춘다: `--slam` 이면 지도를 만들고, 아니면 자리만 찾는다 (`idle`) → `map → odom` TF |
| `map_server` · `map_saver` | srf-map | `map` | `artifacts/srf_recycling_ws/maps/` 의 지도를 읽고 쓴다 |
| `map_marker` | srf-map | `map` | 지도의 마커 · 구역 (`markers.yaml`) |
| `map_catalog` | srf-map | `map` | 지도 목록 · 바꾸기 · 저장, 마지막 지도 · 자리 이어받기 |
| `global_costmap` · `local_costmap` | srf-nav (Nav2) | `nav2` | 저장된 지도 · 깊이 카메라 (또는 라이다) 의 장애물 · keepout · inflation · 속도 구역 / 몸 둘레 1×1 m |
| `planner_server` | srf-nav (Nav2) | `nav2` | NavFn · ThetaStar · Smac2D · SmacHybrid |
| `controller_server` | srf-nav (Nav2) | `nav2` | RegulatedPurePursuit → `cmd_vel_nav` (50 Hz) |
| `behavior_server` | srf-nav (Nav2) | `nav2` | 제자리 돌기 · 물러나기로 풀기 → `cmd_vel_nav` |
| `bt_navigator` | srf-nav (Nav2) | `nav2` | `navigate_to_pose` · `navigate_through_poses`. 1 s 마다 다시 계획, 풀기 3 번 |
| `explore` | srf-nav | `nav2` | 모르는 경계 탐색 |
| `nav_cell_planner` | `engine/nodes/nav/` | `nav2` | 미로 칸 · 통로 → 거쳐 갈 점 → `navigate_through_poses` |
| `moveit_planner` · `moveit_executor` · `move_group` | srf-manipulation (MoveIt) | `moveit` | 팔 계획 · 실행 (`move_action`) |
| `joint_state_mux` | srf-mux | `arm` | 우선순위가 가장 높은 팔 관절 명령을 고른다 → `arm_joint_command` |
| `arm_servo` | srf-manipulation | `arm` | 움직이는 목표를 속도 · 가속도 한계 안에서 부드럽게 따라간다 → mux (40) |
| `twist_mux` | srf-mux | 항상 | 바퀴 명령 우선순위 → `cmd_vel_mux` |
| `velocity_smoother` | srf-nav | 항상 | 가속도 · 속도 한계 → `cmd_vel_smoothed` (충돌 감시가 꺼져 있으면 `cmd_vel`) |
| `collision_monitor` | srf-nav | `collision`, SLAM 센서에 라이다 | 앞 다각형에 라이다 점이 있으면 늦추고 · 세운다 → `cmd_vel` |
| `vla_pilot` | `engine/nodes/vla/` | `camera` | 액션 `vla_pick` — 미션이 부를 때만 VLA 서버에 묻고 바퀴 · 팔을 움직인다 |
| `mission_manager` | `engine/nodes/mission/` | 항상 | 분리수거 미션 · 스킬 (액션 `recycle`, viz 의 분리수거 탭) — [mission.md](mission_KO.md) |

---

## 6. 바퀴 명령이 지나는 길

바퀴를 움직이려는 곳이 여럿이라 **우선순위로 하나만 지나가고**, 그다음 부드럽게 다듬고 충돌을 거른다 (`engine/engine.cpp`).

```mermaid
flowchart LR
  N["Nav2 controller · behavior<br/>(mission_manager 도)<br/>cmd_vel_nav · 우선순위 10 · 0.3 s"] --> M
  R["mission_manager · vla_pilot<br/>cmd_vel_recycle · 우선순위 50 · 0.5 s"] --> M
  T["사람 (viz · ROS 2)<br/>cmd_vel_teleop · 우선순위 100 · 0.5 s"] --> M
  M["twist_mux<br/>→ cmd_vel_mux"] --> S["velocity_smoother<br/>0.26 m/s · 1.0 rad/s<br/>가속 0.5 m/s² · 2.0 rad/s²<br/>→ cmd_vel_smoothed"]
  S --> C["collision_monitor<br/>→ cmd_vel"]
  C --> D["diff_drive_controller"] --> O["OpenCR 바퀴"]
```

- 입력마다 정해진 시간 안에 새 명령이 없으면 빠진다 → 보내던 노드가 죽으면 바퀴가 선다.
- 회전 한도 1.0 rad/s: 빨리 돌면 자기 위치를 잃어서, 모든 회전을 여기서 막는다.
- `collision_monitor`: 멈춤 다각형은 몸 앞 6 cm (x 0–0.13, y ±0.14), 감속 다각형은 앞 20 cm (x 0–0.27, y ±0.17, 0.6 배). 미로에서는 벽이 늘 가까워 회전은 늦추지 않는다 (`slowdown_rotation=false`). teleop 과 `cmd_vel_recycle` (물체로 다가가는 단계) 때는 보지 않는다 — 안 그러면 목표 물체를 장애물로 보고 서 버린다.

---

## 7. 팔 명령이 지나는 길

controller 를 바꾸는 대신, `joint_state_mux` 가 여러 관절 명령 토픽 가운데 **살아 있는 것 중 우선순위가 가장 높은 것** 을 고른다 (`engine/engine.cpp`).

```mermaid
flowchart LR
  MV["MoveIt executor"] --> JT["joint_trajectory_controller<br/>→ arm_joint_command_moveit (10)"]
  TR["미션의 따라보기 스킬<br/>arm_servo/joint_target"] --> SV["arm_servo<br/>→ arm_joint_command_servo (40)"]
  MS["mission_manager · vla_pilot<br/>arm_joint_command_mission (50)"]
  TP["viz 에서 손으로<br/>arm_joint_command_teleop (100)"]
  JT & SV & MS & TP --> MUX["joint_state_mux<br/>→ arm_joint_command"]
  MUX --> AC["arm_command_controller<br/>(명령을 그대로 넘긴다, 항상 켬)"] --> O["OpenCR A 줄 → 팔"]
```

- 관절: `joint1~4` + `gripper_left_joint` (그리퍼는 손가락 하나의 m, −0.010 = 다 닫힘 ~ 0.019).
- 관절 한계 (`engine/nodes/mission/mission_policy.hpp`): joint1–3 ±π, joint4 −1.79–2.04 rad. MoveIt 과 `arm_servo` 가 같이 쓴다.
- MoveIt 파라미터: 관절 속도 0.35 rad/s · 가속도 1.0, 직선 움직임 0.08 m/s, 손끝의 가장 낮은 높이는 base_link 에서 −0.005 m (바닥 위 5 mm 까지 — 바닥의 물체를 집으려고). 이름 붙은 자세는 `artifacts/srf_recycling_ws/configs/poses/manipulator.json` 에서 읽는다.

---

## 8. 자기 위치 · TF

```text
map ──(cartographer_node)──▶ odom ──(ekf_filter_node)──▶ base_footprint ──(robot_state_publisher, URDF)──▶ base_link → base_scan · imu_link · link1~5 · camera_* · pi_camera_*
```

- `diff_drive_controller` 는 토픽 `odom` 만 내고 TF 는 내지 않는다 (`publish_tf=false`). TF 는 EKF 가 낸다.
- EKF 는 바퀴의 **속도** (선 · 각) 와 IMU 자이로만 쓴다. 바퀴 각도를 바로 믿으면 바퀴가 미끄러질 때마다 방향이 틀어진다.
- Cartographer 는 예측한 자리에서 벗어나는 것에 큰 벌을 준다 (`translation/rotation_delta_cost_weight` 카메라 50, 라이다 4) — 사람이나 물체가 맞춤을 끌고 가지 않게.

---

## 9. 주요 토픽 · 서비스 · 액션

엔진 바탕 (장치 · 상태) 이 내는 것:

| 이름 | 종류 | 누가 | 내용 |
|---|---|---|---|
| `imu` | 토픽 Imu | OpenCrImuSensor | 50 Hz 로 읽음 (펌웨어 20 Hz), `imu_link` |
| `scan` | 토픽 LaserScan | Lds03Sensor | 10 Hz, `base_scan` |
| `camera/color/image_raw` · `camera/depth/image_rect_raw` | 토픽 Image | RealSenseSensor | JPEG · 16UC1 mm |
| `odom` · `joint_states` | 토픽 | `diff_drive_controller` · `joint_state_broadcaster` | 바퀴 odometry · 관절 상태 |
| `diagnostics` | 토픽 | robot_status · 드라이버 · system agent | OpenCR · LDS-03 · D435 · 컴퓨터 자원 |
| `arm_status` | 토픽 String | robot_status | `present=…;err=…` 팔 요약 (0.5 s) |
| `cmd_vel_teleop` · `cmd_vel_nav` · `cmd_vel_recycle` → `cmd_vel` | 토픽 Twist | 6 절 | 바퀴 명령의 길 |
| `arm_joint_command_*` → `arm_joint_command` | 토픽 JointState | 7 절 | 팔 명령의 길 |
| `arm/set_torque` | 서비스 SetBool | robot_status | 팔 전체의 토크 |
| `arm/set_torque_joints` | 서비스 String | robot_status | `"1,0,,1,"` = joint1–4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로) |
| `arm/stop` · `arm/reset` | 서비스 | robot_status | 지금 자세로 멈춤 · 모터 다시 켜기 (`all` · 관절 번호 · `gripper`) |
| `buzzer` · `buzzer/melody` | 서비스 | robot_status | 삑 (Hz · ms) · 이름 붙은 멜로디 |
| `buzzer/play` | 토픽 String | → robot_status | 멜로디 이름 (미션이 단계마다 하나 울린다) |

분리수거 노드들이 내는 것, `object_detector` 포함 (자세한 것은 노드마다의 문서):

| 이름 | 종류 | 노드 |
|---|---|---|
| `recycle` | 액션 (String) | mission_manager — 분리수거 · 스킬 명령 |
| `recycle/status` · `skills/status` | 토픽 (latched) | mission_manager |
| `recycle/stop` · `recycle/policies` · `skills/stop` | 서비스 | mission_manager |
| `object_detector/seen` · `tracks` · `shapes` · `held` · `status`, `camera/fov` | 토픽 | object_detector (PC) |
| `object_detector/watch` · `set_watch` · `model` · `remember` · `forget` · `shape_lock` · `shape_reset` · `set_shape_class` | 서비스 | object_detector (PC) |
| `object_detector/lock` | 토픽 (입력) | object_detector (PC) |
| `vla_pick` | 액션 | vla_pilot |
| `vla_pilot/status` · `vla_pilot/model` | 토픽 · 서비스 | vla_pilot |
| `nav_cell/plan` · `goto` · `preview` · `cancel` | 서비스 | nav_cell_planner |
| `navigate_through_poses` · `compute_path_through_poses` · `move_action` | 액션 (srf) | bt_navigator · planner_server · move_group |

---

## 10. 설정 파일 (`artifacts/srf_recycling_ws/configs/`)

자리는 환경 변수로 바꿀 수 있다 (모두의 뿌리는 `SRF_RECYCLING_WS_ARTIFACTS_DIR`, 하나씩은 `artifacts/srf_recycling_ws/configs` 의 `SRF_RECYCLING_WS_CONFIG_DIR` · `SRF_RECYCLING_WS_CALIBRATION_DIR`, `artifacts/srf_recycling_ws/configs/policy/mission` 의 `SRF_RECYCLING_WS_POLICY_DIR`). 다시 학습하지 않고 바꿀 수 있게 코드 밖에 둔 값들이다.

| 파일 | 읽는 쪽 | 언제 | 내용 |
|---|---|---|---|
| `ml/model.json` | object_detector · vla_pilot (`engine/nodes/model_config.hpp`) | 켤 때 · viz 에서 모델을 고르면 노드가 고쳐 쓴다 | `{"detector":{"model"}, "vla":{"model","url"}, "planner":{"mode"}}` 쓸 모델과 집는 방법 |
| `poses/manipulator.json` | 엔진 (MoveIt 자세) · 미션 | 엔진을 켤 때 · 미션 명령마다 | 이름 붙은 팔 자세 (`stow` · `cruise`) 와 동작 (밀기 · 당기기 · 치기) |
| `policy/mission/*.yaml` | mission_manager · vla_pilot | 명령마다 | 미션 정책 (`default` · `vla` · `vla-local`, 형식은 `schema.yaml`) |
| `detector/real_realsense_ignore.json` (`sim_…`) | object_detector | 켤 때 | `rgb`: 종류마다 네모 넓이로 헛것을 거른다 · `depth`: 깊이로만 찾은 것을 거른다 (그리퍼 가림 · 벽 · 긴 물체 · 높이) |
| `detector/real_realsense_gripper_ignore_mask.json` (`sim_…`) | object_detector | 켤 때 | 손목 그림에서 그리퍼가 보이는 자리 (그리퍼를 벌린 정도마다 다각형 — `rgb`: 색 그림 좌표에서 검출 네모를 거른다; `depth`: 깊이 그림 좌표에서 깊이 픽셀을 지운다. 시뮬레이터의 깊이 쪽은 `tools/gripper-mask/make_depth_mask.py` 로 쟀고, 진짜 로봇의 깊이 쪽은 아직 rgb 에서 시야각으로 바꾼 어림값이다) |
| `offset/real_vla_gripper_offset.json` (`sim_…`) | mission_manager · vla_pilot | 명령마다 | 겨냥 보정 (px), VLA 관절 보정 (rad) |

엔진 안의 값 (Nav2 · MoveIt · 충돌 감시 · controller 파라미터) 은 파일이 아니라 코드 `engine/engine.cpp` 에 있다.

`engine/nodes/server_health.hpp` 는 노드가 검출 · VLA 서버의 `GET /health` 를 스스로 묻고 그 결과를 자기 상태 토픽에 싣게 하는 함수다 — viz 가 브라우저에서 서버에 바로 물으면 "로봇이 서버에 닿는지" 는 알 수 없기 때문이다.

---

## 11. 빠르기

| 무엇 | 빠르기 | 근거 |
|---|---|---|
| controller | 100 Hz | `control_period 0.01` |
| 장치 읽기 · 쓰기 (OpenCR) | 50 Hz | `control_read/write_period 0.02` |
| OpenCR → `S` · `I` · `M` 줄 | 20 Hz | 펌웨어 `STATUS_HZ` |
| IMU 읽기 · EKF | 50 Hz | `imu_period` · `frequency` |
| 라이다 | 10 Hz | `scan_period` |
| 카메라 보기 / 깊이를 내는 한도 | 60 Hz / 30 Hz (스트림 30 fps) | `real/run.cpp` |
| Nav2 controller | 50 Hz | `controller_frequency` |
| velocity_smoother | 100 Hz | `frequency` |
| local costmap | 10 Hz | `update_frequency` |
| robot_status 진단 / `arm_status` | 1 s / 0.5 s | `robot_status_node.cpp` |

---

## 12. 폴더 지도

```text
engine/
├── main.cpp                 진짜 로봇 실행 파일의 시작 → run_engine(…, "full")
├── run.cpp · run.hpp        인자 · 환경 변수 → Context · 장치 · Engine (진짜 로봇)
├── engine.cpp · engine.hpp  Engine: 옵션 → 노드 짜기 · 켜기 / 끄기
├── description/             URDF · SRDF · 메시 (srf_recycling_ws_description)
└── nodes/
    ├── status/              robot_status
    ├── model_config.hpp     artifacts/srf_recycling_ws/configs/ml/model.json 읽기 · 쓰기
    ├── server_health.hpp    AI 서버 /health 확인
    ├── mission/             mission_manager · 스킬 · 정책
    ├── camera/              그리퍼 가림 · 검출 거르기 (object-detector 와 같이 쓴다)
    ├── map_cells.hpp        지도의 빈 칸 · 벽 칸
    ├── nav/                 nav_cell_planner
    └── vla/                 vla_pilot
object-detector/             PC 프로그램: object_detector · 3D 재구성 · 창
cartographer/                PC 프로그램으로 도는 SLAM (run-cartographer.sh)
tools/cross/                 Pi 크로스 빌드 · 배포
```

하드웨어 드라이버 (장치 + 센서 / 제어 노드) 는 `../../libs/opencr-srf`, `../../libs/lds03-srf`, `../../libs/realsense-srf` 에, OpenCR 펌웨어는 `../../libs/opencr-srf/firmware/` 에 있다.
같이 쓰는 노드는 `../../libs/` 아래 저마다의 저장소에 있고 이름은 위 노드 목록에 있다. 바탕 (노드, 토픽, executor) 은 `../../libs/srf-engine` 이다.
