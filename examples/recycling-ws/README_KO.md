[English](README.md) · 한국어

# recycling-ws — 분리수거

**미로를 치우는 로봇.** 팔 달린 TurtleBot3가 바닥의 캔, 페트병, 종이팩을 찾아 통 셋에 나누어 넣는다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-examples).

![위에서 본 시뮬레이션 미로: 로봇, 캔, 페트병, 종이팩, 길을 막는 상자, 하얀 수거함 셋](documents/images/overview.png)

*시뮬레이터 속의 미로. 오른쪽의 하얀 상자 셋이 수거함이다.*

| 찾고, 집고, 나눈다 | 프로그램은 하나 | 여기서 시작한다 |
|---|---|---|
| 손목의 카메라로 바닥의 물건을 찾고, 팔로 집어 저마다의 통에 넣는다. | 같은 엔진이 로봇에서도 시뮬레이터에서도 돈다. | [빨리 시작하기](#빨리-시작하기)로 시뮬레이터와 웹 화면을 연다. 물건을 찾으려면 [준비](documents/setup_KO.md)의 모델도 있어야 한다. |

## 무엇이 들어 있나

SRF 위에 만든 프로젝트 3 의 미션 작업 폴더다. 로봇이 **막힌 미로 (2.4 × 2.0 m)** 를 돌아다니며 바닥에서 캔 · 페트병 · 종이팩을 찾아 집고,
동쪽 벽을 따라 놓인 **종류별 수거함 3 개** 에 하나씩 넣은 뒤 출발한 자리로 돌아온다. 길을 막은 종이 상자는 피해 간다. 로봇 몸이 상자나 벽에 닿으면 감점이다.

- 로봇: ROBOTIS TurtleBot3 Manipulation (Waffle Pi + OpenMANIPULATOR-X) + **손목 RealSense D435** — [`engine/description/srf_recycling_ws_description`](engine/description/srf_recycling_ws_description/README_KO.md)
  (차체 앞을 보는 파이카메라는 URDF 에 자리만 있다. 엔진과 시뮬레이터에는 아직 드라이버도 토픽도 없다)
- 새 컴퓨터 준비 (빌드 · venv · 모델 · AI 서버 · pak 에 배포): [documents/setup.md](documents/setup_KO.md)
- 문서 차례: [documents/README.md](documents/README_KO.md) — 미션 흐름 [mission.md](documents/mission_KO.md) · 구조 [architecture.md](documents/architecture_KO.md) · 엔진 [engine.md](documents/engine_KO.md) · 과제 요약 [brief.md](documents/brief_KO.md)

## 한눈에 — 무엇이 어디서 도나

| 부분 | 폴더 | 하는 일 |
|---|---|---|
| 엔진 (로봇 프로그램) | `engine/` | 센서 · 바퀴 · 팔 드라이버, SLAM · Nav2 · MoveIt, 미션 노드 (`mission_manager`), VLA 집기 (`vla_pilot`) |
| 물체 검출기 (PC 프로그램) | `object-detector/` | 물체를 찾는다: 손목 깊이로 3D 를 만들고 검출 서버가 종류를 알려 준다 → 지도 위 마커. 미션에 꼭 필요하다 |
| 시뮬레이터 | `simulator/` | MuJoCo 물리 미로와 가짜 센서에 같은 엔진을 돌린다 (진짜 로봇과 같은 코드) |
| 웹 Viz | `viz/web/` | 브라우저 :8080 — 카메라, 지도, 미션 명령, 마커 고치기, 팔 움직이기 ([viz/web/README.md](viz/web/README_KO.md)) |
| AI 서버 (PC) | `tools/`, `ml/` | 검출 :8768 · VLA :8766 · AI API 관문 :8769 — HTTP 로 부른다 ([ml/README.md](ml/README_KO.md)) |
| 데이터 | `data-maker/`, `simulator/tools/` | 진짜 로봇 사진 모으기 · 라벨 붙이기 · 정답이 저절로 붙는 시뮬레이터 데이터 · VLA 시범 녹화 |
| 하드웨어 드라이버 | `../../libs/opencr-srf/`, `../../libs/lds03-srf/`, `../../libs/realsense-srf/` (submodule) | 장치마다 센서 / 제어 노드와 함께 — OpenCR (바퀴, 팔, IMU, 버저 + [펌웨어](https://github.com/dooboostore-robotics/opencr-srf/blob/main/firmware/README_KO.md)), LDS-03 라이다, RealSense D435 |
| 지도 · 설정 | `artifacts/srf_recycling_ws/maps/`, `artifacts/srf_recycling_ws/configs/` | 지도 + 마커; 미션 정책, 팔 자세, 모델 고르기, 검출 거르기 |

로봇 쪽 짜임, 시뮬레이터의 가짜 장치, 웹 Viz 뼈대는 `default-ws` 에서 가져와 이 프로젝트에서 따로 고쳐 간다. 프레임워크 자체는 `../../libs/` 의 `srf-…` submodule 이다.

## 빨리 시작하기

새 컴퓨터라면 시스템 패키지를 깔고 submodule 까지 clone 하는 것이 먼저다: [srf-examples › 시작하기](../../README_KO.md#시작하기) (macOS 와 Ubuntu, 한 걸음씩). 그다음 이 폴더에서:

```bash
./build.sh                       # mac: build-mac/, Linux: build/  (고를 수 있는 것: all robot simulator tests viz-web data-maker tools)
./run-tests.sh                   # srf 와 이 폴더의 단위 시험
./run-simulator-vizweb.sh        # 시뮬레이터 + 웹 Viz → http://localhost:8080/ (Ctrl-C 로 둘 다 끈다)
```

검출 서버와 물체 검출기까지 ([documents/setup.md](documents/setup_KO.md) 의 파이썬 환경과 모델이 있어야 한다):

```bash
./run-simulator-vizweb-ai.sh     # 검출 서버 (:8768) + 시뮬레이터 + 웹 Viz → http://localhost:8080/  → '분리수거' 패널에서 "분리수거해"
./run-object-detector.sh --sim   # 다른 터미널에서: 물체를 찾는다 (창)
./stop-simulator-vizweb-ai.sh
```

## 미션 — 지금 코드가 하는 일

자세한 흐름, 다시 시도, 판정은 [documents/mission.md](documents/mission_KO.md), 단계별 구조는 [documents/software-architecture/](documents/software-architecture/README_KO.md) 에 있다.

1. "분리수거해" 라는 명령을 받으면 캔 · 페트 · 종이 셋을 모두 찾는다. 명령은 낱말 규칙으로 알아듣는다 (LLM 없음).
2. 제자리에서 한 바퀴 돌며 둘러보고, 찾는 종류의 물체 마커 가운데 가장 가까운 것으로 간다. 남은 것이 없으면 `search_11` → `search_12` → `search_13` 으로 옮긴다.
3. 물체 앞에서 손목 깊이 그림으로 다시 재고 종류를 확인한다 → 집는다 (기본: 정해진 동작; 고를 수 있음: 집는 순간만 VLA) → 그리퍼 전류로 쥐었는지 확인한다.
4. 그 종류의 수거함 앞 자리 (`bin_3x_approach` 마커) 로 가서 던져 넣거나, 다가가서 떨어뜨린다. 수거함 자리는 **지도의 마커로 이미 안다** (찾지 않는다).
5. 세 종류를 다 넣었거나 탐색 지점을 다 썼으면 `robot_home` 으로 돌아와 팔을 접는다.

명령: `분리수거해` · `중지` · `중지하고 처음위치로` — 웹 Viz 의 분리수거 패널에서. 정책 (빠르기, 거리, VLA 켜기 / 끄기 등) 은 `artifacts/srf_recycling_ws/configs/policy/mission/*.yaml` 에서 고르고, 명령할 때마다 다시 읽는다.

## 시뮬레이터 — 프로젝트 3 미로

```bash
./run-simulator.sh                                     # seed 42, 캔 · 페트 · 종이 하나씩, 상자 1–3 개
./run-simulator.sh --seed 7 --scene multi --target can --items 4 --obstacles 2
./run-simulator-vizweb.sh                              # 시뮬레이터 + 웹 Viz (:8080)
```

시설 · 수거함 셋 · 로봇과 출발 자리는 `configs/worlds/recycling-facility.yaml` 에 있다 (다른 파일은 `--world 파일.yaml`). 골판지 상자와 물품은 여기 없다: `--seed` 로 흩뿌리고, 파일에 있는 것은 피한다. 이 파일을 고쳐 저장하고 다시 켜면 그대로 나온다: 손으로, 또는 화면에서 끌어 옮기는 편집기로 (`srf-simulator` 를 지으면 나온다). 수거함은 옮길 수 있지만 돌릴 수는 없다. 벽이나 수거함을 옮기면 로봇이 쓰는 지도를 새로 만든다.

```bash
srf_simulator_editor configs/worlds/recycling-facility.yaml --package srf_recycling_ws_description=engine/description/srf_recycling_ws_description
```

배치 (srf-simulator `srf_simulator/worlds/recycling_facility_world.hpp` 의 `RecyclingFacilityLayout`; 원점 = 바깥 테이프 선의 왼쪽 아래 모서리):

| 것 | 자세히 |
|---|---|
| 벽 | 바깥 판 12 장 (높이 0.30 m — 진짜 판의 높이를 재면 고칠 것) + 안쪽 칸막이 I1 (x 1.575, 남쪽에서 0.455 까지) · I2 (x 0.82, 북쪽에서 1.55 까지), 기둥 14 개 |
| 출발 | 출발 구역 (0.10, 0.10)–(0.75, 0.90); 로봇은 (0.55, 0.55) 에서 +X 를 본다 |
| 수거함 | x 2.20 에: 캔 y 0.5 · 페트 1.0 · 종이 1.5. 잰 안쪽 189 × 239 mm, 높이 160 mm, 입구에 25 mm 턱. 안쪽 뒷벽에 AprilTag 30 · 31 · 32 |
| 물품 | 코카콜라 250 ml 캔 · Monster Ball 소다 220 ml 페트 (라벨 없음, 음료가 조금 남음) · 초코 / 말차 에몽 190 ml 종이팩. 저마다 25 % 는 찌그러졌고 절반은 누웠다 (`--lying-ratio`), 말랑한 몸 (MuJoCo flex) |
| 장애물 | 종이 상자 20.5 × 7 × 20.5 cm, 150 g — 밀리고 넘어진다. `--obstacles N` (기본: seed 에 따라 1–3 개) |

![수거함](documents/images/bins.png)

장면 (`--scene`, `--target`, `--items`, `--seed` — seed 가 같으면 배치도 같다):

| 장면 | 만드는 것 |
|---|---|
| `normal` | target 을 주면: 그 종류 하나 + 다른 종류들; 안 주면: 캔 · 페트 · 종이 하나씩 (넷째부터는 아무거나) |
| `multi` | 같은 종류 둘 + 나머지 |
| `ambiguous` | target 이 아닌 종류만 (애매한 물품은 없앴다 — 사실상 `absent` 에 가깝다) |
| `absent` | target 종류의 물품이 없다 (target 이 없으면 미로가 비어 있다) |

| normal | multi | ambiguous | absent |
|---|---|---|---|
| ![](documents/images/camera_normal.png) | ![](documents/images/camera_multi.png) | ![](documents/images/camera_ambiguous.png) | ![](documents/images/camera_absent.png) |

(위: `--target can`, 출발 자리의 손목 카메라)

물리 · 센서:
- **MuJoCo** (2 ms 걸음): 집기, 밀기, 넘어짐이 접촉과 마찰에서 나온다. 로봇은 URDF 에서 바로 만든다.
- 라이다 360 줄기 10 Hz (0.12–3.5 m), IMU · 엔코더 · 바퀴 미끄러짐 잡음, D435 색 640×360 69° · 깊이 σ 5 mm. `--no-noise` 로 모두 끈다.
- 검출 흉내 (`run-object-detector.sh --sim`): 0.55 s 늦음 · 30 % 놓침 · 8 % 종류 바뀜 (`SRF_SIM_DETECT_LATENCY/DROP/FLIP`).
- 감점: 팔 끝 · 그리퍼 · 카메라가 아닌 로봇 몸이 상자나 벽에 새로 닿을 때마다 센다.

주요 옵션 (`simulator/main.cpp`): `--world` `--seed` `--scene` `--target` `--items` `--lying-ratio` `--obstacles` `--bin-capacity` `--camera WxH` `--no-noise`
`--map NAME` `--no-map` `--slam` `--speed X` (0 = 멈춤) `--headless` `--screenshot PATH` `--duration SEC` `--port` (기본 9000).

정답 · 시험 도구:
- 토픽 `recycling/truth` (String JSON, 250 ms): 물품마다 종류 · 자리 · 누웠나 · 상태 (`work_area` `floor` `held` `on_robot` `bin`) · 맞는 수거함에 들었나, 그리고 로봇, 상자, 감점 합계.
- 서비스 `recycling/reset` (`{"seed":7,"scene":"multi","target":"can","items":3,"obstacles":2,"robot_home":true}`), `sim/edit` (물품과 상자를 옮기고, 넘어뜨리고, 더한다 — 창에서 Ctrl+끌기와 같다).
- `SIM_DEBUG_GRASP=1` 이면 1 초마다 `[truth]` 로그 한 줄. 미션 시험: `simulator/tools/recycle_trial.py mission|pick|deliver`; 분석: `simulator/tools/trial_report.py`.
- 창 없이 그림 뽑기: `build-mac/srf_recycling_ws_snapshot --seed 7 --scene multi --target can --out DIR` → color · depth · overview · cell · closeup · side · front · truth.json.

## 지도 · 마커

시뮬레이터와 진짜 로봇 모두 켤 때 이 차례로 지도를 고른다: `--map` > `artifacts/srf_recycling_ws/maps/map.json` (마지막 지도) > `recycling_facility`.
`recycling_facility` 는 시뮬레이터 배치를 5 cm 로 그린 **정답 지도** 이다 (연습용). 진짜 미로에서는 SLAM 으로 만든다. 자세히: [artifacts/srf_recycling_ws/maps/README.md](artifacts/srf_recycling_ws/maps/README_KO.md)

| 마커 · 구역 | 뜻 |
|---|---|
| `robot_home` | 출발하고 돌아오는 자리 |
| `search_1..13` | 탐색 지점. 미션은 11 → 12 → 13 을 쓴다 |
| `bin_30/31/32` · `bin_3x_approach` | 수거함 자리 · 넣을 때 설 자리 |
| `cell_*` · `gate_*` | 없어도 됨: 미로 칸과 칸 사이 통로. viz 에서 칸 단위로 길을 낼 때 쓴다 (`nav_cell_planner`). 이 저장소의 지도에는 없다 |

웹 Viz 의 "미션-마커" 탭에서 고치고 저장한다 (`map_catalog/save_map`).

## AI 서버

로봇 (Pi) 은 모델을 돌리지 않고 PC 의 서버를 HTTP 로 부른다. 자세히: [ml/README.md](ml/README_KO.md); 주소: [documents/network.md](documents/network_KO.md)

| 서버 | 포트 | 부르는 쪽 | 켜기 / 끄기 |
|---|---|---|---|
| 검출 (기본 YOLO-OBB) | 8768 `POST /detect/<model>` | `object-detector` (PC 프로그램) | `./run-ai-servers.sh` (= `run-detect-server.sh`) / `./stop-detect-server.sh` |
| VLA (SmolVLA) | 8766 `POST /act/<run>/<step>` | `vla_pilot` (정책에서 켰을 때만) | `./run-vla-server.sh [run/step]` / `./stop-vla-server.sh` |
| AI API 관문 (cloude) | 8769 `POST /<provider>/vla` | **부르는 곳 없음** (엔진은 `/health` 만 보여 준다) | `tools/run-cloude.sh` / `tools/stop-cloude.sh` ([README](tools/cloude/README_KO.md)) |
| VLM · LLM | 8766 · 8767 | **부르는 곳 없음** (스크립트만 남았다) | `run-vlm-server.sh` · `run-llm-server.sh` |

- VLA 와 VLM 은 둘 다 8766 을 써서 한 PC 에서 같이 못 돈다.
- 쓰는 모델: `artifacts/srf_recycling_ws/configs/ml/model.json` (웹 Viz 의 Object Detector · VLA 패널에서 바꾸면 노드가 고쳐 쓴다).
- `./status-ai-servers.sh` (기본은 검출만), `./stop-ai-servers.sh` (cloude 는 안 끈다).

## 진짜 로봇

```bash
./tools/cross/ship-pak.sh        # PC 에서 arm64 로 크로스 빌드 → pak 에 배포 (build-pi.sh + deploy-pi.sh)
# pak 에서
~/srf-robot/examples/recycling-ws/run.sh     # srf_recycling_ws_real, 마지막 지도와 자리에서 시작한다
./stop.sh
./run-viz-web.sh                 # PC 에서, 웹 Viz 를 pak.local:9000 에 붙인다
./run-object-detector.sh --server 127.0.0.1:9100     # PC 에서, 웹 Viz 를 거쳐
```

옵션, 노드, 토픽: [documents/engine.md](documents/engine_KO.md). 데이터 모으기: [data-maker/README.md](data-maker/README_KO.md) (진짜 로봇 사진 · 라벨러 http://127.0.0.1:7860/).

## 켜고 끄는 스크립트 (이 폴더 바로 아래)

| 무엇 | 켜기 | 끄기 |
|---|---|---|
| 시뮬레이터 (Qt 창) | `./run-simulator.sh` | `./stop-simulator.sh` |
| 시뮬레이터 + 웹 Viz | `./run-simulator-vizweb.sh` | `./stop-simulator.sh` |
| 검출 서버 + 시뮬레이터 + 웹 Viz | `./run-simulator-vizweb-ai.sh` | `./stop-simulator-vizweb-ai.sh` |
| 물체 검출기 (PC) | `./run-object-detector.sh` | 창을 닫거나 Ctrl-C |
| 웹 Viz (진짜 로봇에 붙기) | `./run-viz-web.sh` | `./stop-viz-web.sh` |
| AI 서버 | 위 표 | `./stop-ai-servers.sh` |
| 진짜 로봇 (pak) | `run.sh` | `./stop.sh` |
