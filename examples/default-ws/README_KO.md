[English](README.md) · 한국어

# default-ws — 실기 TurtleBot3 (C++ SRF)

OpenMANIPULATOR-X 팔과 RealSense D435를 단 TurtleBot3 Waffle Pi를 움직이는 C++ 워크스페이스다.
라즈베리파이가 로봇 엔진을 돌린다. OpenCR이 바퀴를, LDS-03이 라이다를 맡는다.
PC는 뷰어를 돌리고, 포트 9000으로 로봇에 붙는다.
같은 엔진은 PC에서 [srf-simulator](../../libs/srf-simulator/README.md) 위에서도 돈다.

```mermaid
flowchart LR
    subgraph Pi["라즈베리파이: srf_default_ws_real"]
        HW["OpenCR · LDS-03 · D435"] --> E["엔진: 센서 · 제어 · nav2 · MoveIt"]
    end
    E -- "PeerNetwork :9000" --> V1["Qt 뷰어"]
    E -- "PeerNetwork :9000" --> V2["웹 뷰어 :8080"]
    E -- "PeerNetwork :9000" --> V3["터미널 뷰어"]
```

## 구성

```text
default-ws/
├── real/main.cpp            # 로봇 진입점 (Pi)
├── engine/                  # 로봇 공통 스택: 실기와 시뮬레이터가 같이 쓴다
│   ├── engine.cpp/.hpp      # 제어 · 센서 · nav2 · MoveIt 조립
│   ├── nodes/               # 노드마다 폴더 (robot_status, rl_nav, llm_input, ...)
│   ├── policy/              # ONNX Runtime 정책과 모델 목록
│   └── description/         # 이 앱의 URDF와 메시 복사본
├── simulator/               # PC 전용: main.cpp, panels/, robots/
├── viz/
│   ├── qt/                  # Qt 뷰어 + 프로젝트 플러그인 (plugins/)
│   ├── web/                 # 웹 뷰어 게이트웨이 + 프로젝트 JS 플러그인 (www/plugins/)
│   └── tui/                 # 터미널 뷰어
├── configs/
│   ├── app.yaml             # 뷰어 설정: package:// 경로와 네트워크 보안
│   ├── robots/              # turtlebot.yaml (URDF · 바퀴 · 모터 · 센서 · 팔)
│   └── worlds/maze.yaml     # 시뮬레이터 월드
├── firmware/pak/            # OpenCR 펌웨어 (드라이버가 기대하는 것의 의도된 복사본)
├── tests/                   # 앱 시험 (드라이버 시험은 각 드라이버 레포에 있다)
├── tools/                   # AI sidecar (LLM, VLM, VLA)와 학습 스크립트
├── artifacts/srf_default_ws/  # 앱 파일: maps/ 와 models/
└── docs/                    # AI, 주행, 시뮬레이터 설명
```

## 빌드

```bash
./build.sh                 # Pi: real + tools · PC: real + tools + simulator + viz-qt + viz-web
./build.sh real            # srf_default_ws_real만
./build.sh simulator       # PC 전용, Qt6 필요
./build.sh tests           # 시험 실행 파일 전부
./build.sh viz-qt          # PC 전용, Qt6 필요
./build.sh viz-web         # PC 전용
./build.sh viz-tui         # 터미널 뷰어, Pi에서도 된다
./build.sh tools           # srf 명령 → $SRF_BUILD_DIR/srf
```

| 변수 | 뜻 |
|---|---|
| `SRF_DEFAULT_WS_JOBS` | 병렬 빌드 수 (기본: ARM은 2, 그 밖에는 모든 코어) |
| `SRF_DEFAULT_WS_PULL=1` | 빌드 전에 `git pull --ff-only`와 하위 모듈 갱신 |

빌드 폴더는 Linux에서 `build/`, macOS에서 `build-mac/`이다 (`paths.sh`).
Pi는 로봇과 `srf` 명령을 빌드한다. Qt와 웹 뷰어는 PC에서 빌드한다.

## 로봇 실행 (Pi)

```bash
./run-real.sh                # 빌드 후 대기 상태로 시작. SLAM은 뷰어에서 켠다
./run-real.sh --slam         # 빌드 후 바로 SLAM(매핑) 시작
./stop-real.sh               # SIGINT, 5초 뒤 강제 종료
```

- 로그에 접속 주소가 나온다: `[srf_default_ws] peer: <ip>:9000`.
- 포트: `SRF_DEFAULT_WS_SERVER_PORT` (기본 9000). `0`이면 네트워크를 끈다.
- 장치: `OPENCR_PORT` (기본 `/dev/opencr`), `LIDAR_PORT` (기본: 자동).
- OpenCR은 켠 뒤 2초 동안 움직이지 않게 둔다. 그동안 IMU가 편향을 잡는다.
- 펌웨어는 `C` 줄이 500 ms 동안 없으면 바퀴를 세운다. 앱도 `cmd_vel`이 0.5초 동안 없으면 0을 보낸다.

주요 옵션 (전체는 `./build/srf_default_ws_real --help`):

| 옵션 | 뜻 |
|---|---|
| `--slam` | 바로 매핑 시작 (없으면 대기) |
| `--record FILE.mcap` | 로봇의 모든 토픽을 MCAP 파일 하나에 녹화 |
| `--maps DIR` | 지도 폴더 (기본: `artifacts/srf_default_ws/maps/`) |
| `--config APP_YAML` | 네트워크 열쇠와 붙을 수 있는 목록을 읽는다 |
| `--no-lidar` · `--no-camera` | 장치 끄기 |
| `--camera-rate` · `--camera-depth-rate` | 영상 주기 (기본 5 Hz, 2 Hz) |
| `--ros2` · `--ros2-namespace NS` | ROS 2 브리지 (`SRF_DEFAULT_WS_WITH_ROS2=ON`으로 빌드했을 때만) |
| `--no-announce` | UDP 9099로 로봇을 알리지 않는다 |

나머지 설정은 환경 변수다. 목록은 `real/main.cpp`의 `usage()`에 있다.

RealSense는 빌드할 때 `librealsense2`가 있으면 쓴다. 자세한 것은 [realsense-srf](../../libs/realsense-srf/README.md).

### 보안

`configs/app.yaml`에 `network.security: true`를 적지 않으면, 같은 네트워크의 누구나 붙어서 명령을 보낼 수 있다.
믿을 수 있는 LAN에서만 돌리고, 포트 9000을 인터넷에 열지 마라.
보안을 켜는 방법은 [peer-network §5](../../libs/srf-engine/docs/peer-network.md#5-security)에 있다.

## 뷰어 (PC)

```bash
./run-viz-qt.sh                                   # Qt 뷰어, Map 탭, pak.local:9000에 접속
SRF_DEFAULT_WS_VIZ_HOST=10.2.150.135 ./run-viz-qt.sh
./run-viz-qt.sh --screenshot /tmp/viz.png --duration 3
./run-viz-web.sh                                  # http://localhost:8080/
SRF_DEFAULT_WS_VIZ_WEB_BIND=0.0.0.0 ./run-viz-web.sh   # 다른 기기에서도: 6자리 PIN 입력
./run-viz-tui.sh                                  # 터미널 뷰어, SSH에서도 된다
./stop-viz-web.sh
```

| 변수 | 기본값 |
|---|---|
| `SRF_DEFAULT_WS_VIZ_HOST` | `pak.local` |
| `SRF_DEFAULT_WS_VIZ_PORT` | `9000` |
| `SRF_DEFAULT_WS_VIZ_FIXED_FRAME` (Qt) | `map` |
| `SRF_DEFAULT_WS_VIZ_TAB` (Qt) | `map` (`3d`, `moveit`, `project`도 된다) |
| `SRF_DEFAULT_WS_VIZ_PLUGINS` (Qt) | `project_panel,slam,maps,navigation,moveit,rl_nav,opencr,lds03,realsense,camera` |
| `SRF_DEFAULT_WS_VIZ_WEB_PORT` | `8080` |
| `SRF_DEFAULT_WS_VIZ_WEB_BIND` | `127.0.0.1` (이 PC만) |

- 텔레옵: `W` `A` `S` `D` 또는 방향키. `Q`와 `Z`로 속도를 바꾼다. `run-viz-qt.sh`는 `--manual`을 넘겨서 텔레옵과 매니퓰레이터 패널을 켠다.
- Qt에서 `--moveit` 또는 `--no-moveit`으로 MoveIt 패널을 켜거나 끈다.
- 플러그인 코드는 `viz/qt/plugins/`와 `viz/web/www/plugins/`에 있다. 플러그인을 만드는 법은 [srf-viz](../../libs/srf-viz/README.md).
- 웹 뷰어 자세한 내용: [srf-viz 웹 문서](../../libs/srf-viz/docs/web.md).

## 시뮬레이터 (PC)

```bash
./run-simulator.sh                         # Qt 진실 뷰 + 로봇 스택, 포트 9000
./run-simulator.sh --pucks 10 --no-noise   # 월드에 퍽 10개, 센서 잡음 없음
./run-simulator.sh --slam                  # SLAM 매핑 모드
./run-simulator.sh --duration 5            # 5초 뒤 종료
./run-simulator-vizweb.sh                  # 시뮬레이터 + 웹 뷰어 (http://localhost:8080/)
./run-simulator-vizqt.sh                   # 시뮬레이터 + Qt 뷰어
./stop-simulator.sh
```

- 옵션: `--world FILE.yaml` (기본 `configs/simulator/worlds/maze.yaml`), `--pucks`, `--seed`, `--no-noise`, `--slam`, `--arm` (기본으로 켜짐), `--config`, `--duration`.
- 로봇 (URDF 와 움직이는 설정) 은 `configs/simulator/robots/turtlebot.yaml`에 있다.
- 월드는 손으로 고치거나 월드 편집기로 고친다: `srf_simulator_editor configs/simulator/worlds/maze.yaml --package default_ws_description=configs/robots/default_ws_description`.
- 시뮬레이터에는 `--record`가 없다. 로봇에서 녹화하거나 [srf bag](../../libs/srf/docs/bag.md)을 쓴다.

## 다른 부분

| 주제 | 읽을 곳 |
|---|---|
| 팔 (MoveIt, 집기, 관절 수동 조작) | [manipulator_KO.md](docs/manipulator_KO.md) |
| 주행 (nav2, 드라이브, 여러 목표, 숨기, 접근) | [nav_KO.md](docs/nav_KO.md) |
| RL 주행 (ONNX Runtime, 대체 컨트롤러) | [onnxruntime_KO.md](docs/onnxruntime_KO.md) |
| 자연어 명령 (규칙 90개) | [commands_KO.md](docs/commands_KO.md) |
| LLM 의도 라우터 | [llm_KO.md](docs/llm_KO.md) |
| 이미지 질의응답 (VLM) | [vlm_KO.md](docs/vlm_KO.md) |
| 학습된 팔 정책 (VLA) | [vla_KO.md](docs/vla_KO.md) |
| 비프음과 멜로디 | [buzzer_KO.md](docs/buzzer_KO.md) |
| 시뮬레이터 자세히 | [simulator_KO.md](docs/simulator_KO.md) |
| AI 부분 목차 | [docs/README_KO.md](docs/README_KO.md) |

AI sidecar (VLA 8765, VLM 8766, LLM 게이트웨이 8767)는 PC에서 `tools/ai-sidecars.sh start|status|stop`으로 돌린다.

## 펌웨어

`firmware/pak/turtlebot_opencr/turtlebot_opencr.ino`는 OpenCR 펌웨어다. [opencr-srf](../../libs/opencr-srf/README.md) 드라이버가 기대하는 것의 의도된 복사본이다. 프로토콜은 [firmware/pak/README_KO.md](firmware/pak/README_KO.md)에 있다.

## 시험

```bash
./run-tests.sh      # build.sh tests로 빌드한 뒤 앱 시험 실행
```

시험은 하드웨어 없이 돈다. OpenCR과 LDS-03 프로토콜, 지도 서버와 저장, 제어 odometry, MoveIt 계획 체인, RL 모델 목록을 확인한다. 드라이버 시험은 각 드라이버 레포에 있다.

## 아직 안 된 것

- 완전한 MoveIt 2 (OMPL 계획 장면, 충돌 세계). 지금은 앱 자체의 URDF 체인 계획기를 쓴다.
- 파라미터, 서비스, 액션의 네트워크 전달. rosbag 없음.
- Cartographer의 전역 루프 탐색. 루프 후보는 추정 자세 둘레 (±0.6 m, ±20°)에서만 찾는다.
