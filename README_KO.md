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
| [multi-snake-formation-driving](examples/multi-snake-formation-driving/README_KO.md) | 로봇 여러 대가 한 줄로: n번은 n−1번을 따라간다. 충전하러 빠지면 뒤가 당겨 오고, 복귀는 맨 뒤. 순서 · 목표 · 충전소는 PC 의 통제실 하나가 정한다. |
| [multi-control-ws](examples/multi-control-ws/README_KO.md) | 진짜 로봇 여러 대(Raspberry Pi TurtleBot 두 대)를 PC의 웹 뷰어 하나로 몬다: 로봇이 PC로 붙어 오고, 저마다 자기 상태를 갖는다. 2D / 3D 지도 화면은 바닥 지도 하나 위에 로봇들을 그리고 로봇마다 표시를 켜고 끄는 표가 있다. 지도(origin · id 있음)를 로봇끼리 복사할 수 있고, 마커는 로봇마다 있다. 시뮬레이터로는 PC 한 대에서 여러 대를 돌린다. |
| [physical-ai-ws](examples/physical-ai-ws/README_KO.md) | 리더와 팔로워: 사람이 팔 달린 TurtleBot 한 대를 손으로 움직이면 둘째 로봇이 똑같이 하고, 그것을 녹화한다. 로봇의 디지털 트윈(srf-twin)도 있다. 아직 시뮬레이터에서만 돌렸고 진짜 로봇에서는 돌려 보지 않았다. |
| [swarm](examples/swarm/README_KO.md) | 드론 48대, 조장 둘, 조작하는 사람 하나: 조장이 죽으면 그 드론들이 다른 조장에게 옮겨 가고 공연이 이어진다. 시뮬레이터에서만 돌렸고 실물 드론은 날려 보지 않았다. |
| [rgbd-slam](examples/rgbd-slam/README_KO.md) | 손에 든 깊이 카메라(RealSense)로 걸으면 지도가 나온다: 바퀴도 라이다도 없다. 진짜 카메라, 시뮬레이터, 녹화로 돈다. |
| [iphone-slam](examples/iphone-slam/README_KO.md) | 아이폰 하나만으로 SLAM: 위치, 2D 지도, 색 있는 3D 지도를 브라우저에서 본다. |
| [openarm](examples/openarm/README_KO.md) | OpenArm의 두 팔: 화면에서 보고 손으로 움직이거나, 휴대폰 두 대를 따라 움직인다. 시뮬레이터에서 돌고, 진짜 팔은 아직 돌려 보지 않았다. |
| [manipulator](examples/manipulator/README_KO.md) | 작업대에 고정된 팔 하나와 손목 카메라: 계획기를 견주고, 배운 정책을 도는 중에 바꿔 끼우고, 팔의 물리값을 찾는다. 아직 시뮬레이터에서만 돌렸다. |
| [twin](examples/twin/README_KO.md) | 디지털 트윈: 로봇과 그 세상을 재고 시뮬레이터에서 돌린다. |
| [rl_recycling](examples/rl_recycling/README_KO.md) | 분리수거 로봇에 배운 주행을 꽂아 원래 제어기와 견준다. 시뮬레이터에서만 돈다. |
| [points-map-surface](examples/points-map-surface/README_KO.md) | 라이다 스캔과 점구름으로 2D, 3D 지도를 만들고 그 위에서 주행한다. 시뮬레이터에서만 돈다. |
| [chameleon](examples/chameleon/README_KO.md) | 터틀봇3 플레이트에 오픈매니퓰레이터-X 네 개를 다리로 단 로봇: 그리퍼로 걷고, 여러 자세를 하고, 지도를 만들어 목표까지 가고, 앞다리로 물건을 집어 등에 싣는다. 시뮬레이터에서만 돌렸고 실물은 아직 없다. |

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
  srf-control/            하드웨어 제어 (ros2_control식): 제어 루프에 붙는 controller 노드
  srf-mux/                명령 고르기: twist_mux, joint_state_mux
  srf-drone-swarm/        드론 여럿을 함께: 계획 하나, 조장, 조원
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
  openarm-srf/            OpenArm 드라이버 (두 팔): 시뮬레이터와 CAN. 진짜 팔에서는 아직
  realsense-srf/          Intel RealSense D400 카메라 드라이버
  iphone-srf/             USB나 Wi-Fi의 iPhone: IMU, 카메라, 깊이 (SensorStream 앱)
  android-srf/            USB나 Wi-Fi의 Android 폰: IMU (SensorServer 앱)
  browser-srf/            브라우저 (휴대폰, PC) 의 센서를 토픽으로: 웹 화면의 탭
  picam-srf/              Raspberry Pi 카메라 (CSI, libcamera)
  ros2-bridge-srf/        ROS 2 다리. 예제에는 필요 없다
  data-studio/            로봇 학습 데이터: 검출 라벨 (라벨 도구), 녹화에서 자른 에피소드 (편집기)
  dooboostore-develop/packages/  웹 컴포넌트 틀 (SWC): 이것으로 만든 웹 화면을 다시 빌드할 때만 필요하다
examples/recycling-ws/      예제: 분리수거 로봇
examples/default-ws/        예제: 기본 TurtleBot3 workspace
examples/multi-control-ws/  예제: 로봇 여러 대, 웹 뷰어 하나
examples/multi-snake-formation-driving/  예제: 한 줄로 달리는 로봇들
examples/physical-ai-ws/    예제: 리더와 팔로워 로봇, 디지털 트윈
examples/swarm/             예제: 함께 나는 드론 48대
examples/chameleon/         예제: 걷는 팔 네 개
examples/rgbd-slam/         예제: 손에 든 깊이 카메라로 SLAM
examples/iphone-slam/       예제: 아이폰으로 SLAM
examples/openarm/           예제: OpenArm의 두 팔
examples/manipulator/       예제: 작업대 위의 팔 하나
examples/twin/              예제: 디지털 트윈
examples/rl_recycling/      예제: 배운 주행을 꽂은 분리수거 로봇
examples/points-map-surface/예제: 2D, 3D 지도와 그 위의 주행
tests/                    라이브러리 여럿을 함께 쓰는 시험용 앱과 시나리오 (simulator, arm-planning, robot-cameras, robot-description, service-events, smoke, openarm-recycling)
templates/my-app/         내 앱의 출발점 — "내 로봇 프로젝트 시작하기" 참고
```

[ROS 2 다리](https://github.com/dooboostore-robotics/ros2-bridge-srf)는 예제에 필요 없다. `-D<APP>_WITH_ROS2=ON`으로 예제를 빌드할 때만 쓰고, 그때는 자리를 함께 준다: `-D<APP>_ROS2_BRIDGE_DIR=<이 저장소>/libs/ros2-bridge-srf`.

예제들은 `../../libs/<name>`에서 라이브러리를 찾는다. 라이브러리마다 따로 빌드할 수도 있다(저마다의 README 참고).

### 앱마다 같은 폴더 모양

`examples/`, `tests/`, `templates/` 의 앱은 모두 같은 모양이다. 필요 없는 폴더는 만들지 않고, 따로 도는 프로그램은 제 이름의 폴더를 가진다 (`twin-meter/`, `object-detector/` …).

```
<앱>/
  build.sh  run-real.sh  run-simulator.sh  run-viz-web.sh  run-viz-qt.sh  run-viz-tui.sh  run-tests.sh  stop-*.sh
  configs/     app.yaml · robots/ (URDF + 메시) · simulator/robots/ (로봇마다 파일 하나) · simulator/worlds/ · lang/ (화면의 글자)
  engine/      실기와 시뮬이 같다 · nodes/ (x_node.*, 클래스 XNode) · hardware/ (실제 부품: 선, 보드) · devices/sensor/ 와 devices/control/ (제어 루프가 읽는 것, 쓰는 것)
  real/        로봇에서 도는 프로그램
  simulator/   PC 에서 시뮬 장치로 도는 프로그램 · hardware/ (대역 장치) · robots/ · world/ · panels/
  viz/         web/ · qt/ · tui/
  firmware/    로봇 보드의 프로그램
  tests/  tools/  docs/  ml/
  artifacts/   앱이 만드는 것: 지도 · 모델 · 녹화
```

`configs/simulator/robots`, `configs/simulator/worlds`, `configs/robots`, `firmware` 는 **일부러 둔 복사본**이다: 로봇마다 조금씩 달라질 수 있게 앱마다 제 것을 가진다. 하나로 합치지 않는다.

드라이버 라이브러리도 같은 폴더를 쓴다: `hardware/`, `devices/sensor/`, `devices/control/`, `nodes/`.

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

더 보기: AI 서버, 진짜 로봇, 지도 — [recycling-ws/README.md](examples/recycling-ws/README_KO.md). 전체 준비(Python 환경, 모델, 로봇에 올리기) — [recycling-ws/docs/setup_KO.md](examples/recycling-ws/docs/setup_KO.md). [default-ws](examples/default-ws/README.md)도 같은 방법으로 빌드한다 (`cd ../default-ws && ./build.sh`).

### 문제 해결

- **`[build] Qt6 Widgets가 필요하다`** — Qt나 pkg-config가 없다: `qt`와 `pkgconf`(macOS) / `qt6-base-dev`와 `pkg-config`(Ubuntu)를 설치한다.
- **`fatal: not a git repository` 또는 빈 `libs/` 폴더** — submodule을 받지 않았다: `git submodule update --init`.
- **`CMake 3.25 or higher is required`** — Ubuntu 22.04의 CMake는 너무 낡았다. [Kitware의 APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 새것을 설치한다.
- **웹 뷰어 페이지가 비어 있다** — 시뮬레이터가 뜨지 않았다. 로그는 `/tmp/srf_recycling_ws_simulator.log`다. 포트 9000이나 8080을 누가 쓰고 있나? 그 프로그램을 멈추거나 `--port`를 준다.
- **`qt.qpa.xcb: could not connect to display`** — 화면이 없다. 위처럼 `QT_QPA_PLATFORM=offscreen`을 쓴다.

## 내 로봇 프로젝트 시작하기

[templates/my-app](templates/my-app) 을 복사한다: 로봇 · 시뮬레이터 · 웹 화면 · 내 노드 하나가 든 작은 완성품이고, 이 저장소의 모든 앱과 폴더 모양이 같다. 폴더마다의 뜻은 그 [README](templates/my-app/README_KO.md) 에 있다.

### 1. 템플릿을 복사하고 라이브러리 넣기

시스템 패키지는 [시작하기](#1-시스템-패키지) 와 같다.

```bash
git clone --recurse-submodules https://github.com/dooboostore-robotics/srf-examples.git   # 있으면 건너뛴다
```

```bash
cp -R srf-examples/templates/my-app my-app && cd my-app && git init
for lib in srf-engine srf srf-mux srf-control srf-tf srf-map srf-localization srf-point-cloud-reconstruction srf-cartographer srf-nav srf-viz srf-teleop opencr-srf lds03-srf srf-simulator; do
  git submodule add https://github.com/dooboostore-robotics/$lib.git libs/$lib
done
```

### 2. 내 이름 붙이기

```bash
name=sweeper   # 영문 · 숫자 · _
grep -rlI my_app . --exclude-dir=libs --exclude-dir=build --exclude-dir=.git | while read -r file; do sed -i.bak "s/my_app/$name/g" "$file" && rm "$file.bak"; done
mv configs/robots/my_app_description "configs/robots/${name}_description"
```

### 3. 돌리기

```bash
./run-simulator.sh     # 시뮬레이터 속의 앱: 창이 뜨고 W A S D 로 몬다
./run-viz-web.sh       # 두 번째 터미널에서. 그리고 여는 주소: http://localhost:8080/
./build/srf/srf topic echo nearest_obstacle   # 세 번째 터미널에서: 내 노드가 하는 말
```

첫 빌드는 MuJoCo 를 받아 만드느라 몇 분 걸린다. 창에는 방이, 웹에는 앱이 보는 것 (라이다, 만들고 있는 지도, 자기 자리) 이 보인다. 내 노드는 `engine/nodes/nearest/` 다. 로봇에서는 `./run-real.sh`, PC 에서는 `SERVER=로봇IP:9000 ./run-viz-web.sh`.

### 4. 필요한 것 고르기

라이브러리는 `CMakeLists.txt` 에, 그 노드는 `engine/engine.cpp` 에 더한다:

| 라이브러리 | 주는 것 | CMake target |
|---|---|---|
| [srf-engine](https://github.com/dooboostore-robotics/srf-engine) | **늘 필요.** 노드, 토픽, 타이머, 파라미터, 서비스, 액션, PeerNetwork | `srf_engine::srf_engine` |
| [srf-nav](https://github.com/dooboostore-robotics/srf-nav) | 내비게이션: Nav2식 planner, controller, costmap, navigator, velocity smoother, collision monitor | `srf_nav::srf_nav` (srf-tf와 srf-map이 필요) |
| [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) | 팔 계획: MoveIt식 move_group, 기구학, 팔 servo | `srf_manipulation::srf_manipulation` |
| [srf-tf](https://github.com/dooboostore-robotics/srf-tf) | **거의 늘 필요.** TF: buffer, listener, broadcaster, robot_state_publisher (URDF → TF), tf_echo | `srf_tf::srf_tf` |
| [srf-localization](https://github.com/dooboostore-robotics/srf-localization) | 바퀴 odometry (diff_drive_odometry)와 odometry + IMU EKF | `srf_localization::srf_localization` |
| [srf-map](https://github.com/dooboostore-robotics/srf-map) | 지도 파일 (nav2 `map.yaml` + PGM), map_server, map_saver, map_catalog, 그리고 map_marker 노드 (이름 있는 마커, 금지 / 속도 구역) | `srf_map::srf_map` |
| [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer) | 2D SLAM: 라이다 scan으로 지도를 만들거나, 있는 지도에서 위치를 찾는다 | `srf_cartographer::srf_cartographer` |
| [srf-control](https://github.com/dooboostore-robotics/srf-control) | 하드웨어 제어 (ros2_control식): 하드웨어 인터페이스, joint state broadcaster, trajectory · forward command · diff drive controller | `srf_control::srf_control` |
| [srf-mux](https://github.com/dooboostore-robotics/srf-mux) | 명령 고르기: twist_mux (내비게이션, 사람 조종 … → 속도 명령 하나), joint_state_mux (팔 관절에 같은 일) | `srf_mux::srf_mux` |
| [srf-drone-swarm](https://github.com/dooboostore-robotics/srf-drone-swarm) | 드론 여럿을 함께: 부딪히지 않는 계획, 조장 · 조원 노드, 장치 인터페이스 | `srf_drone_swarm::srf_drone_swarm` |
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
| [iphone-srf](https://github.com/dooboostore-robotics/iphone-srf) | USB나 Wi-Fi의 iPhone을 IMU, 카메라, 깊이 센서로 (SensorStream 앱). 진짜 iPhone에서 IMU와 GPS, 그리고 Wi-Fi로 깊이와 색 있는 점구름이 온다 | `iphone_srf::iphone_srf` · `iphone_srf::viz_web` / `viz_qt` / `viz_tui` |
| [android-srf](https://github.com/dooboostore-robotics/android-srf) | Android 폰을 IMU로 (SensorServer 앱). 아직 진짜 폰으로 해 보지 않았다 | `android_srf::android_srf` · `android_srf::viz_web` / `viz_qt` / `viz_tui` |
| [browser-srf](https://github.com/dooboostore-robotics/browser-srf) | 휴대폰이나 PC를 앱 없이 브라우저로 센서로 쓴다: 웹 화면의 "입력" 탭에서 움직임, 터치, 단추, 카메라, 마이크, GPS가 토픽으로 나간다. 진짜 휴대폰에서는 아직 안 해 봤다 | `browser_srf::viz_web` |
| [picam-srf](https://github.com/dooboostore-robotics/picam-srf) | Raspberry Pi 카메라 (CSI, libcamera)를 컬러 카메라로. 아직 진짜 Raspberry Pi로 해 보지 않았다 | `picam_srf::picam_srf` · `picam_srf::hardware` · `picam_srf::viz_web` / `viz_qt` / `viz_tui` |
| [openarm-srf](https://github.com/dooboostore-robotics/openarm-srf) | OpenArm 두 팔과 그리퍼: E-STOP, 한계, srf-control 하드웨어 인터페이스. 시뮬레이터의 팔과 CAN으로 붙는 진짜 팔. 진짜 팔에서는 아직 돌려 보지 않았다 | `openarm_srf::openarm_srf` · `openarm_srf::hardware` (CAN, Linux) · `openarm_srf::simulator` |
| [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf) · [lds03-srf](https://github.com/dooboostore-robotics/lds03-srf) · [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) | 하드웨어 드라이버: ROBOTIS OpenCR 보드 (바퀴, 팔, IMU), LDS-03 라이다, RealSense D400 카메라 (libjpeg. 진짜 카메라에는 librealsense2) | `opencr_srf::opencr_srf` · `lds03_srf::lds03_srf` · `realsense_srf::realsense_srf` |

### 5. 다음에 볼 것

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
