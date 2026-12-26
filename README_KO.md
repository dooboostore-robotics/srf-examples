[English](README.md) · 한국어

# srf-examples

**만들고, 돌리고, 고쳐 볼 로봇 한 벌씩.** SRF로 만든 완성된 앱이다. PC의 시뮬레이터와 로봇에서 같은 코드가 돈다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-examples).

![나무 바닥, 경사로, 상자가 있는 시뮬레이션 방과 로봇 둘. 하나는 팔이 달렸다](docs/images/front/hero.jpg)

*시뮬레이터 속의 방과 TurtleBot3 두 대. 한 대는 팔이 달렸다.*

| 시뮬레이터에서 시작한다 | 완성된 것을 본다 | 그다음 내 것을 만든다 |
|---|---|---|
| 로봇이 없어도 된다. [시작하기](#시작하기)대로 분리수거 로봇을 빌드해 시뮬레이터에서 켠다. | 분리수거를 하는 로봇, 지도 하나를 같이 쓰는 로봇 여럿, 다른 로봇을 따라 하는 로봇이 있다. | [내 로봇 프로젝트 시작하기](#내-로봇-프로젝트-시작하기)는 노드 하나에서 시작해 하나씩 더한다. |

## 무엇이 들어 있나

ROS 2식 C++ 로봇 framework인 [srf](https://github.com/dooboostore-robotics/srf)로 만든 완성된 로봇 응용 프로그램들이다. 예제마다 빌드하고 돌려 볼 수 있는 workspace이고, 같은 코드가 진짜 로봇(Raspberry Pi)과 PC의 시뮬레이터에서 돈다.

| 예제 | 무엇인가 |
|---|---|
| [recycling-ws](examples/recycling-ws/README_KO.md) | 분리수거 로봇: 손목에 RealSense D435를 단 TurtleBot3 Manipulation(Waffle Pi + OpenMANIPULATOR-X)이 미로에서 캔, 페트병, 종이팩을 찾아 집고 맞는 통에 넣는다. 임무 skill, 물체 검출, 웹 뷰어, MuJoCo 시뮬레이터, ML 도구. |
| [default-ws](examples/default-ws/README.md) | 기본 TurtleBot3 workspace: Pi에 OpenCR + LDS-03, SLAM, 내비게이션, 팔 제어, Qt와 웹 뷰어. 내 로봇의 출발점. |
| [multi-control-ws](examples/multi-control-ws/README_KO.md) | 진짜 로봇 여러 대(Raspberry Pi TurtleBot 두 대)를 PC의 웹 뷰어 하나로 몬다: 로봇이 PC로 붙어 오고, 저마다 자기 상태를 갖는다. 2D / 3D 지도 화면은 바닥 지도 하나 위에 로봇들을 그리고 로봇마다 표시를 켜고 끄는 표가 있다. 지도(origin · id 있음)를 로봇끼리 복사할 수 있고, 마커는 로봇마다 있다. 시뮬레이터로는 PC 한 대에서 여러 대를 돌린다. |
| [physical-ai-ws](examples/physical-ai-ws/README_KO.md) | 리더와 팔로워: 사람이 팔 달린 TurtleBot 한 대를 손으로 움직이면 둘째 로봇이 똑같이 하고, 그것을 녹화한다. 로봇의 디지털 트윈(srf-twin)도 있다. 아직 시뮬레이터에서만 돌렸고 진짜 로봇에서는 돌려 보지 않았다. |

## 흐름

```mermaid
flowchart LR
    HW["로봇 하드웨어"] <--> D
    SIM["srf-simulator<br/>대신하는 장치"] <--> D
    subgraph APP["내 앱"]
        D["드라이버 노드<br/>바퀴 · 라이다 · 카메라"] <-->|토픽| L["라이브러리 노드<br/>SLAM · 내비게이션 · 팔"]
        L <-->|"토픽 · 액션"| Y["내 노드"]
    end
    APP <-->|네트워크| V["뷰어<br/>웹 · Qt · 터미널"]
    APP <-->|네트워크| C["srf 명령"]
```

같은 앱이 로봇과 시뮬레이터에서 돈다: 드라이버 노드 아래의 장치만 바뀐다. 노드, 토픽, 네트워크가 움직이는 법: [srf-engine](https://github.com/dooboostore-robotics/srf-engine).

## 폴더

```
libs/                     이 예제들이 쓰는 라이브러리와 도구, git submodule
  srf/                    srf 명령 (topic · service · bag), srf::bag 녹화, 전체 문서
  srf-engine/             핵심 라이브러리: 노드, 토픽, 액션, peer network
  srf-nav/                내비게이션: Nav2식 묶음, navigator, velocity smoother, collision monitor
  srf-manipulation/       팔: MoveIt식 계획, 팔 servo, URDF 팔 사슬
  srf-tf/                 좌표 변환: TF buffer, listener, broadcaster, robot_state_publisher
  srf-localization/       바퀴 odometry와 odometry + IMU EKF
  srf-map/                지도 파일 (nav2 map.yaml + PGM)과 지도 마커 / 구역
  srf-cartographer/       2D SLAM: 지도 만들기와 위치 찾기
  srf-control/            하드웨어 제어 (ros2_control식): controller manager와 controller
  srf-mux/                명령 고르기: twist_mux, joint_state_mux
  srf-teleop/             손으로 몰기: leader_follower, 뷰어의 teleop 패널
  srf-imu/                imu_merge: IMU 여럿을 하나로
  srf-lidar/              lidar_merge: 2D 라이다 스캔 여럿을 하나로
  srf-point-cloud/        point_cloud_merge: point cloud 여럿을 하나로
  srf-point-cloud-reconstruction/  point cloud에서 3D 표면(TSDF)과 물체
  srf-scheduler/          cron식 스케줄러: 정한 시각에 액션 goal
  srf-system-agent/       로봇 OS의 노드: 자원, 명령, 터미널 (+ 뷰어 패널)
  srf-viz/                뷰어: Qt (3D/2D), 웹, 터미널
  srf-simulator/          MuJoCo로 만든 시뮬레이터 핵심과 truth view
  srf-twin/               디지털 트윈: 센서로 만든 지도를 시뮬레이터 세계로, 보정, 실시간 따라 하기
  srf-gym/                시뮬레이터에서 배우는 Python 도구 (강화 학습)
  opencr-srf/             ROBOTIS OpenCR 드라이버 (바퀴, 팔, IMU) + 보드 펌웨어
  lds03-srf/              ROBOTIS LDS-03 라이다 드라이버
  realsense-srf/          Intel RealSense D400 카메라 드라이버
  iphone-srf/             USB로 꽂은 iPhone: IMU, 카메라, 깊이 (SensorStream 앱)
  android-srf/            USB나 Wi-Fi의 Android 폰: IMU (SensorServer 앱)
  picam-srf/              Raspberry Pi 카메라 (CSI, libcamera)
  data-studio/            로봇 학습 데이터: 검출 라벨 (라벨 도구), 녹화에서 자른 에피소드 (편집기)
  dooboostore-develop/packages/  웹 컴포넌트 틀 (SWC): 이것으로 만든 웹 화면을 다시 빌드할 때만 필요하다
examples/recycling-ws/      예제: 분리수거 로봇
examples/default-ws/        예제: 기본 TurtleBot3 workspace
examples/multi-control-ws/  예제: 로봇 여러 대, 웹 뷰어 하나
examples/physical-ai-ws/    예제: 리더와 팔로워 로봇, 디지털 트윈
tests/                    라이브러리 여럿을 함께 쓰는 시험용 앱과 시나리오 (rgbd-slam, rl_recycling, points-map-surface, simulator, twin)
templates/my-robot/       내 로봇의 출발점 — "내 로봇 프로젝트 시작하기" 참고
```

submodule이 아닌 것: [ROS 2 bridge](https://github.com/dooboostore-robotics/ros2-bridge-srf) — 예제에는 필요 없다. `-D<APP>_WITH_ROS2=ON`으로 예제를 빌드하려면 srf-examples 옆에 clone한다 (`../ros2-bridge-srf`).

예제들은 `../../libs/<name>`에서 라이브러리를 찾는다. 라이브러리마다 따로 빌드할 수도 있다(저마다의 README 참고).

## 시작하기

블록을 차례대로 복사하면 분리수거 로봇(엔진, 시뮬레이터, 웹 뷰어)을 빌드해 시뮬레이터에서 시작한다. 1–4단계는 macOS에서(새로 clone해서) 적힌 그대로 돌려 봤다. 5단계와 Ubuntu 블록은 아직 처음부터 끝까지 확인하지 않았다.

### 1. 시스템 패키지

CMake 3.25 이상, C++20 컴파일러, git, pkg-config, zlib, zstd, libsodium, libjpeg, Qt 6(시뮬레이터 창). MuJoCo와 srf 라이브러리는 저장소에 딸려 온다.

**macOS** — Xcode Command Line Tools(컴파일러, git, zlib)와 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake pkgconf zstd libsodium qt jpeg-turbo
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake pkg-config git zlib1g-dev libzstd-dev libsodium-dev libjpeg-dev qt6-base-dev
sudo apt install -y qt6-multimedia-dev      # optional: the simulator's buzzer sound
```

macOS에서는 Apple Clang 21 (Xcode 27) + CMake 3.28, 그리고 GCC 13 + CMake 3.28 (Ubuntu 24.04), GCC 15 + CMake 4.2 (Ubuntu 26.04)로 시험했다.


### 2. 소스 받기

```bash
git clone --recursive https://github.com/dooboostore-robotics/srf-examples.git && cd srf-examples
```

`--recursive`는 `libs/` 아래의 srf 라이브러리(git submodule, https)도 받는다. 이미 그것 없이 clone했으면 `git submodule update --init`을 돌린다.

### 3. 빌드

```bash
cd examples/recycling-ws && ./build.sh
```

`./build.sh`는 로봇 엔진, `srf` 명령, 시뮬레이터, 웹 뷰어를 설정하고 빌드한다(Raspberry Pi에서는 엔진만). 결과는 macOS에서 `build-mac/`, Linux에서 `build/`에 생기고, 뷰어용으로 `../libs/srf/build-mac` / `build`도 생긴다. 첫 빌드는 MuJoCo도 컴파일하므로 몇 분 걸린다.

### 4. 테스트

```bash
./run-tests.sh
```

`srf_engine_tests`, `srf_simulator_tests`, `srf_bag_tests`, `srf_recycling_ws_tests`를 돌린다. 저마다 `all tests passed (N ran)`을 찍는다.

### 5. 시뮬레이터에서 돌리기

```bash
./run-simulator-vizweb.sh
```

`[run-simulator-vizweb] http://localhost:8080/  (simulator 127.0.0.1:9000)`을 찍는다. 시뮬레이터 창에는 미로가, <http://localhost:8080/>에는 로봇이 보는 것(지도, 라이다, 카메라, 자세)이 나온다. 웹 뷰어의 분리수거 패널에서 `분리수거해`를 보내면 로봇이 임무를 시작한다. Ctrl-C로 둘 다 멈춘다. 화면이 없는 컴퓨터(SSH, 컨테이너)에서는 `QT_QPA_PLATFORM=offscreen ./run-simulator-vizweb.sh`로 돌리고 웹 뷰어는 다른 컴퓨터에서 연다(포트 8080).

더 보기: AI 서버, 진짜 로봇, 지도 — [recycling-ws/README.md](examples/recycling-ws/README_KO.md). 전체 준비(Python 환경, 모델, 로봇에 올리기) — [recycling-ws/documents/setup_KO.md](examples/recycling-ws/documents/setup_KO.md). [default-ws](examples/default-ws/README.md)도 같은 방법으로 빌드한다 (`cd ../default-ws && ./build.sh`).

### 문제 해결

- **`[build] Qt6 Widgets가 필요하다`** — Qt나 pkg-config가 없다: `qt`와 `pkgconf`(macOS) / `qt6-base-dev`와 `pkg-config`(Ubuntu)를 설치한다.
- **`fatal: not a git repository` 또는 빈 `libs/` 폴더** — submodule을 받지 않았다: `git submodule update --init`.
- **`CMake 3.25 or higher is required`** — Ubuntu 22.04의 CMake는 너무 낡았다. [Kitware의 APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 새것을 설치한다.
- **웹 뷰어 페이지가 비어 있다** — 시뮬레이터가 뜨지 않았다. 로그는 `/tmp/srf_recycling_ws_simulator.log`다. 포트 9000이나 8080을 누가 쓰고 있나? 그 프로그램을 멈추거나 `--port`를 준다.
- **`qt.qpa.xcb: could not connect to display`** — 화면이 없다. 위처럼 `QT_QPA_PLATFORM=offscreen`을 쓴다.

## 내 로봇 프로젝트 시작하기

라이브러리를 모아 내 로봇을 만든다: 드라이버 노드 하나, 라이브러리 노드 하나, 내가 쓴 노드 하나를 프로그램 하나에 담고, 뷰어와 `srf` 명령이 거기에 붙는다. 같은 파일이 [templates/my-robot](templates/my-robot)에 있다 — 이 저장소가 있으면 `cat` 블록 둘 대신 그것을 복사한다. 모든 블록을 macOS와 깨끗한 Ubuntu 24.04, 26.04에서 적힌 그대로 돌려 봤다.

### 1. 프로젝트를 만들고 라이브러리 넣기

필요한 것 — CMake 3.25+, C++20 컴파일러, git, zlib, zstd, libsodium (여기에는 Qt, libjpeg, pkg-config가 필요 없다). **macOS**:

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

그다음:

```bash
mkdir my-robot && cd my-robot && git init
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf.git libs/srf
git submodule add https://github.com/dooboostore-robotics/srf-nav.git libs/srf-nav
git submodule add https://github.com/dooboostore-robotics/lds03-srf.git libs/lds03-srf
git submodule add https://github.com/dooboostore-robotics/srf-viz.git libs/srf-viz
git submodule add https://github.com/dooboostore-robotics/srf-teleop.git libs/srf-teleop
```

로봇에 필요한 것을 고른다:

| 라이브러리 | 주는 것 | CMake target |
|---|---|---|
| [srf-engine](https://github.com/dooboostore-robotics/srf-engine) | **늘 필요.** 노드, 토픽, 타이머, 파라미터, 서비스, 액션, PeerNetwork | `srf_engine::srf_engine` |
| [srf-nav](https://github.com/dooboostore-robotics/srf-nav) | 내비게이션: Nav2식 planner, controller, costmap, navigator, velocity smoother, collision monitor | `srf_nav::srf_nav` (srf-tf와 srf-map이 필요) |
| [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) | 팔 계획: MoveIt식 move_group, 기구학, 팔 servo | `srf_manipulation::srf_manipulation` |
| [srf-tf](https://github.com/dooboostore-robotics/srf-tf) | **거의 늘 필요.** TF: buffer, listener, broadcaster, robot_state_publisher (URDF → TF), tf_echo | `srf_tf::srf_tf` |
| [srf-localization](https://github.com/dooboostore-robotics/srf-localization) | 바퀴 odometry (diff_drive_odometry)와 odometry + IMU EKF | `srf_localization::srf_localization` |
| [srf-map](https://github.com/dooboostore-robotics/srf-map) | 지도 파일 (nav2 `map.yaml` + PGM), map_server, map_saver, map_catalog, 그리고 map_marker 노드 (이름 있는 마커, 금지 / 속도 구역) | `srf_map::srf_map` |
| [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer) | 2D SLAM: 라이다 scan으로 지도를 만들거나, 있는 지도에서 위치를 찾는다 | `srf_cartographer::srf_cartographer` |
| [srf-control](https://github.com/dooboostore-robotics/srf-control) | 하드웨어 제어 (ros2_control식): 하드웨어 인터페이스, controller manager, joint state broadcaster, trajectory · forward command · diff drive controller | `srf_control::srf_control` |
| [srf-mux](https://github.com/dooboostore-robotics/srf-mux) | 명령 고르기: twist_mux (내비게이션, 사람 조종 … → 속도 명령 하나), joint_state_mux (팔 관절에 같은 일) | `srf_mux::srf_mux` |
| [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop) | 손으로 몰기: 뷰어의 teleop 패널과 키, leader_follower (손으로 움직인 로봇이 다른 로봇을 몬다) | `srf_teleop::viz_web` / `viz_qt` / `viz_tui` · `srf_teleop::srf_teleop` |
| [srf-imu](https://github.com/dooboostore-robotics/srf-imu) | imu_merge: IMU 여럿(보드, 휴대폰 …) → `imu/data` 하나 | `srf_imu::srf_imu` |
| [srf-lidar](https://github.com/dooboostore-robotics/srf-lidar) | lidar_merge: 2D 라이다 여럿(앞, 뒤 …) → `merged/scan` 하나 | `srf_lidar::srf_lidar` |
| [srf-point-cloud](https://github.com/dooboostore-robotics/srf-point-cloud) | point_cloud_merge: 센서 여럿의 point cloud → 하나로, 한 프레임에서 한 시각으로 | `srf_point_cloud::srf_point_cloud` |
| [srf-point-cloud-reconstruction](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction) | nvblox와 같은 생각의 3D 복원: 카메라의 point cloud에서 TSDF 표면과 바닥 위의 물체 | `srf_point_cloud_reconstruction::srf_point_cloud_reconstruction` |
| [srf-scheduler](https://github.com/dooboostore-robotics/srf-scheduler) | cron식 스케줄러: 정한 시각에 액션 goal을 보내고 실행 기록을 남긴다 | `srf_scheduler::srf_scheduler` |
| [srf-system-agent](https://github.com/dooboostore-robotics/srf-system-agent) | 로봇 OS의 노드: CPU / RAM / GPU / 온도, 셸 명령, 웹 터미널. 뷰어 패널은 `viz/`에 | `srf_system_agent::srf_system_agent` · `srf_system_agent::viz_web` / `viz_qt` / `viz_tui` |
| [srf-viz](https://github.com/dooboostore-robotics/srf-viz) | 뷰어: 웹 (브라우저), 터미널 (SSH), Qt (Qt6 필요) | `srf_viz::web` · `srf_viz::tui` · `srf_viz::qt` |
| [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) | MuJoCo 시뮬레이터, 세계들, TurtleBot 하나, truth view (Qt6) | `srf_simulator::srf_simulator` · `srf_simulator::assets` · `srf_simulator::qt` |
| [srf-twin](https://github.com/dooboostore-robotics/srf-twin) | srf-simulator 위의 디지털 트윈: 보정, 실시간 따라 하기, 센서로 만든 지도를 세계로 (Qt6). 아직 진짜 로봇과 써 보지 않았다 | `srf_twin::srf_twin` |
| [srf-gym](https://github.com/dooboostore-robotics/srf-gym) | 시뮬레이터에서 하는 강화 학습, Isaac Lab처럼 짰고 ONNX로 내보낸다 | Python 패키지 `srf_gym` |
| [srf](https://github.com/dooboostore-robotics/srf) | `srf` 명령 (토픽 · 서비스 · bag · discover)과 프로세스 안에서 녹화하기 | `srf::bag` |
| [iphone-srf](https://github.com/dooboostore-robotics/iphone-srf) | USB로 꽂은 iPhone을 IMU, 카메라, 깊이 센서로 (SensorStream 앱). 진짜 iPhone에서 IMU와 GPS는 된다. 카메라는 오지 않았다 | `iphone_srf::iphone_srf` · `iphone_srf::viz_web` / `viz_qt` / `viz_tui` |
| [android-srf](https://github.com/dooboostore-robotics/android-srf) | Android 폰을 IMU로 (SensorServer 앱). 아직 진짜 폰으로 해 보지 않았다 | `android_srf::android_srf` · `android_srf::viz_web` / `viz_qt` / `viz_tui` |
| [picam-srf](https://github.com/dooboostore-robotics/picam-srf) | Raspberry Pi 카메라 (CSI, libcamera)를 컬러 카메라로. 아직 진짜 Raspberry Pi로 해 보지 않았다 | `picam_srf::picam_srf` · `picam_srf::device` · `picam_srf::viz_web` / `viz_qt` / `viz_tui` |
| [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf) · [lds03-srf](https://github.com/dooboostore-robotics/lds03-srf) · [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) | 하드웨어 드라이버: ROBOTIS OpenCR 보드 (바퀴, 팔, IMU), LDS-03 라이다, RealSense D400 카메라 (libjpeg. 진짜 카메라에는 librealsense2) | `opencr_srf::opencr_srf` · `lds03_srf::lds03_srf` · `realsense_srf::realsense_srf` |

submodule을 쓰기 싫으면 CMake의 FetchContent로도 라이브러리를 받을 수 있다 — 다음 단계의 `add_subdirectory(libs/…)` 줄들을 이런 것으로 바꾼다:

```cmake
include(FetchContent)
FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_Declare(srf_nav GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-nav.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_Declare(lds03_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/lds03-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_engine srf_nav lds03_srf)   # engine first: the others use its srf_engine::srf_engine
```

### 2. 빌드 파일

```bash
cat > CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# srf libraries (git submodules under libs/). The engine goes first: every other library
# then uses this srf_engine::srf_engine instead of fetching its own.
set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/libs/srf-engine" CACHE PATH "srf-engine checkout")
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf)             # the srf command (build/libs/srf/srf) and srf::bag
add_subdirectory(libs/srf-nav)         # srf_nav::srf_nav
add_subdirectory(libs/lds03-srf)       # lds03_srf::lds03_srf
set(SRF_BUILD_VIZ OFF)                 # Qt viewer: turn on if Qt6 is installed
set(SRF_BUILD_VIZ_TUI OFF)             # terminal viewer: turn on to get it (downloads FTXUI)
add_subdirectory(libs/srf-viz)         # viewers
add_subdirectory(libs/srf-teleop)      # srf_teleop::viz_web: driving from the web viewer

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav lds03_srf::lds03_srf)   # srf_engine::srf_engine comes with them

add_executable(my_robot_viz viz.cpp)   # the web viewer
target_link_libraries(my_robot_viz PRIVATE srf_viz::web srf_teleop::viz_web)
CMAKE
```

### 3. 프로그램

`StandInLidar`가 LDS-03을 대신하므로 하드웨어 없이 돈다 — 드라이버의 노드는 아무 `LdsDevice`나 받고, 시뮬레이터도 이렇게 자기 것을 끼운다. `BaseNode`가 내 노드다: 타이머 하나, 구독 하나, 내는 것 둘.

```bash
cat > main.cpp <<'CPP'
// my_robot: a driver node (with a stand-in device), a library node and a node of your own,
// listening on port 9000 so viewers and the srf command can attach.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <thread>
#include <vector>

#include "lds03_srf/nodes/lds03_node.hpp"
#include "lds03_srf/lds_device.hpp"
#include "srf_engine/app.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {

// Stand-in for the LDS-03 lidar: a round wall 1.5 m away. On the robot, hand the node
// std::make_unique<lds03_srf::Lds03Device>("") instead (include "lds03_srf/lds03_device.hpp").
class StandInLidar final : public lds03_srf::LdsDevice {
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  std::optional<srf_engine::msgs::LaserScan> take_scan(double stamp) override {
    srf_engine::msgs::LaserScan scan;
    scan.header.stamp = stamp;
    scan.angle_increment = 2.0 * std::numbers::pi / 360.0;
    scan.angle_max = 2.0 * std::numbers::pi - scan.angle_increment;
    scan.range_min = 0.12;
    scan.range_max = 3.5;
    scan.ranges.assign(360, 1.5F);
    ++scans_;
    return scan;
  }
  [[nodiscard]] std::uint64_t scans() const override { return scans_; }
  [[nodiscard]] std::uint64_t bad_packets() const override { return 0; }
  [[nodiscard]] double scan_age() const override { return 0.0; }
  [[nodiscard]] const std::string& port() const override { return port_; }

 private:
  std::uint64_t scans_ = 0;
  std::string port_ = "stand-in";
};

// Your own node: a pretend wheel base. It drives from cmd_vel and publishes where it is
// (odom topic + odom → base_footprint TF) 20 times a second.
class BaseNode final : public srf_engine::Node {
 public:
  explicit BaseNode(srf_engine::Context& context) : Node(context, "base"), tf_(*this), static_tf_(*this) {
    static_tf_.send_transform({{now(), "base_footprint"}, "base_scan", {{0.0, 0.0, 0.17}, {}}});
    cmd_vel_ = subscribe<srf_engine::msgs::Twist>("cmd_vel", [this](const srf_engine::msgs::Twist& twist) { command_ = twist; },
                                           srf_engine::QOS_COMMAND);
    odom_ = create_publisher<srf_engine::msgs::Odometry>("odom");
    timer_ = create_timer(0.05, [this] { step(0.05); });
  }

 private:
  void step(double dt) {
    yaw_ += command_.angular.z * dt;
    x_ += command_.linear.x * std::cos(yaw_) * dt;
    y_ += command_.linear.x * std::sin(yaw_) * dt;
    const srf_engine::msgs::Quaternion q{0.0, 0.0, std::sin(yaw_ / 2.0), std::cos(yaw_ / 2.0)};
    tf_.send_transform({{now(), "odom"}, "base_footprint", {{x_, y_, 0.0}, q}});
    srf_engine::msgs::Odometry odom;
    odom.header = {now(), "odom"};
    odom.child_frame_id = "base_footprint";
    odom.pose.pose = {{x_, y_, 0.0}, q};
    odom.twist.twist = command_;
    odom_.publish(odom);
  }

  srf_tf::TransformBroadcaster tf_;
  srf_tf::StaticTransformBroadcaster static_tf_;
  srf_engine::Subscription<srf_engine::msgs::Twist> cmd_vel_;
  srf_engine::Publisher<srf_engine::msgs::Odometry> odom_;
  srf_engine::Timer timer_;
  srf_engine::msgs::Twist command_;  // callbacks of one node never run at the same time: no lock needed
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
};

std::atomic<bool> running{true};

}  // namespace

int main() {
  std::signal(SIGINT, [](int) { running = false; });
  std::signal(SIGTERM, [](int) { running = false; });

  StandInLidar lidar;  // declared before the app: the lidar node borrows it

  srf_engine::net::PeerNetworkOptions network;
  network.name = "my_robot";
  network.host = "0.0.0.0";  // listen here for viewers and the srf command
  network.port = 9000;
  // Security is off by default: anyone on the network may attach and send commands. Turn it on before others can reach it

  srf_engine::App app(
      [&lidar](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        // driver (lds03-srf): publishes `scan`
        nodes.push_back(std::make_unique<lds03_srf::Lds03Node>(context, lidar));
        // library node (srf-nav): the viewer's teleop (cmd_vel_teleop) → acceleration limits → cmd_vel
        nodes.push_back(std::make_unique<srf_nav::VelocitySmootherNode>(
            context, "velocity_smoother",
            std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_in_topic", std::string("cmd_vel_teleop")},
                                                   {"cmd_vel_out_topic", std::string("cmd_vel")}}));
        // your node
        nodes.push_back(std::make_unique<BaseNode>(context));
        return nodes;
      },
      network);
  if (!app.context().sensors().start()) {  // run the sensor loops (the lidar) once all nodes exist
    std::fprintf(stderr, "my_robot: a sensor failed to start\n");
    return 1;
  }

  std::printf("my_robot: listening on port 9000 — Ctrl-C to stop\n");
  std::fflush(stdout);
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}  // destroying app stops the nodes, timers and the network
CPP
```

웹 뷰어도 작은 프로그램이라 패널을 내가 고른다:

```bash
cat > viz.cpp <<'CPP'
// my_robot_viz: the web viewer with driving. Like srf-viz's own srf_viz_web, plus the teleop panel and W/A/S/D keys of srf-teleop.
#include <cstdio>
#include <string>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  srf_viz::web::VizWebPluginRegistry registry;
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});

  srf_engine::net::PeerNetworkOptions network;
  network.name = "my_robot_viz";
  network.trust_known_apps = true;
  network.relay = false;
  network.add_server(options.robot_host, options.robot_port, options.server_key);
  network.secret_key = options.secret_key;
  (options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config)).add_tool_network(network, false, options.security);  // security on when a key was given
  srf_engine::App app(nullptr, network);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  return web.run();
}
CPP
```

### 4. 빌드하고 돌리기

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
./build/my_robot
```

(빌드하는 동안 컴퓨터가 너무 느려지면: 기본 Makefile generator에서 `-j`만 쓰면 모든 일을 한꺼번에 시작한다 — `-j 4`를 쓴다.) `my_robot: listening on port 9000 — Ctrl-C to stop`을 찍는다. 둘째 터미널에서, 같은 폴더에서:

```bash
./build/libs/srf/srf topic list
```

`scan` (`sensor_msgs/LaserScan`), `odom`, `tf`, `tf_static`, `cmd_vel_teleop`, `cmd_vel`, `diagnostics`, `rosout`, `parameter_events`, `srf/apps`가 나온다. `./build/libs/srf/srf topic hz scan`은 10 Hz쯤을 보여 준다(Ctrl-C로 멈춘다). 그다음 웹 뷰어를 시작한다:

```bash
./build/my_robot_viz --server 127.0.0.1:9000 --port 8080
```

<http://localhost:8080/>을 연다(휴대폰에서 보려면 `--bind 0.0.0.0`을 더하고, 그 주소를 열어 터미널에 나온 6자리 PIN을 넣는다). 로봇 둘레에 라이다 고리(1.5 m 떨어진 둥근 벽)가 보인다. W/A/S/D(또는 Teleop 패널의 화살표)로 몬다 — 뷰어가 `cmd_vel_teleop`을 내고, velocity smoother가 그것을 제한해 `cmd_vel`로 만들고, `BaseNode`가 돌고 달린다. "로봇 따라가기"를 켜면 화면이 로봇을 따라가므로 고리는 로봇 둘레에 있고 `odom` 프레임이 뒤로 멀어진다.

### 5. 다음에 볼 것

- 진짜 하드웨어: `StandInLidar`를 `std::make_unique<lds03_srf::Lds03Device>("")`로 바꾸고, 바퀴용으로 [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf)의 `OpenCrNode`를 더한다 — [default-ws](examples/default-ws/README.md)가 베껴 올 수 있는 가장 작은 완성된 로봇이다(OpenCR + LDS-03, SLAM, 내비게이션, 팔, Qt와 웹 뷰어).
- 완전한 응용 프로그램 — 임무 논리, 물체 검출, 카메라, 자기 시뮬레이터와 웹 패널: [recycling-ws](examples/recycling-ws/README_KO.md).
- 라이브러리마다 README에 자기 시작하기와 API 설명이 있다.

## submodule 다루기

`libs/<name>`은 저마다 하나의 git 저장소이고, 이 예제들을 시험한 commit에 고정되어 있다. srf-examples는 그 commit만 기록하고 라이브러리의 파일은 담지 않는다.

**srf-examples와 거기에 맞는 라이브러리 commit을 함께 받기:**

```bash
git pull --recurse-submodules
git submodule update --init --recursive    # also picks up a library added since your clone
```

`git config submodule.recurse true`를 한 번 해 두면 그냥 `git pull` / `git checkout`도 이렇게 한다.

**라이브러리를 가장 새 `main`으로 옮기기** (전부 옮기려면 경로를 뺀다):

```bash
git submodule update --remote libs/srf     # or any other libs/<name>
cd examples/recycling-ws && ./build.sh && ./run-tests.sh   # check the examples still build and pass
git add libs/srf && git commit -m "libs/srf: update"
```

**여기서 라이브러리를 고치기.** `submodule update` 뒤의 라이브러리는 detached HEAD 상태다(그 안에서 `git status`가 "HEAD detached"라고 한다). 거기서 한 commit은 어느 branch에도 속하지 않아 잃어버리기 쉽다. 먼저 branch로 옮긴다:

```bash
cd libs/srf-engine
git switch main && git pull
# edit, build, test …
git commit -am "…" && git push            # push the library first
cd ../..
git add libs/srf-engine && git commit -m "libs/srf-engine: …"   # then record the new commit here
```

라이브러리를 srf-examples보다 먼저 push한다. 아니면 다른 사람들이 받을 수 없는 commit을 가리키게 된다.

**문제 해결**

| 증상 | 고치는 법 |
|---|---|
| `libs/<name>`이 비었다, CMake가 `../libs/<name>`을 찾지 못한다 | `git submodule update --init --recursive` |
| 내가 하지 않은 `modified: libs/<name> (new commits)`가 `git status`에 나온다 | submodule 없이 pull했다: `git submodule update --recursive` |
| update할 때 `... but it did not contain <sha>`나 `not our ref` | 라이브러리의 commit을 push하지 않았다. commit한 사람에게 라이브러리를 push해 달라고 한다 |
| 예전에 받은 clone이 아직 `srf-libs/`나 SSH 주소를 가리킨다 | `git submodule sync --recursive && git submodule update --init --recursive`, 그다음 옛 `srf-libs/` 폴더를 지운다 |
