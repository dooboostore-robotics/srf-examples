[English](README.md) · 한국어

# 웹 Viz — 브라우저로 로봇을 보고 움직이기

목표: 로봇 (진짜 pak 또는 시뮬레이터) 을 **브라우저 하나로** 보고 시킨다. Pi 에는 GUI 프로그램을 깔지 않는다.
PC 에서 관문 (`srf_recycling_ws_viz_web`) 이 로봇의 SRF 서버 (TCP 9000) 에 붙고, 브라우저는 이 관문에 HTTP + WebSocket 으로 붙는다.

```text
브라우저 ──HTTP/WebSocket (:8080, /ws)── srf_recycling_ws_viz_web (PC) ──SRF (TCP :9000)── 로봇 엔진 (pak) / 시뮬레이터
```

까닭: 로봇의 토픽은 SRF 바이너리 프레임이라 브라우저가 바로 못 읽는다. 관문이 토픽을 이어 주고 (프레임은 그대로 WebSocket 으로 넘긴다),
브라우저가 못 하는 srf 서비스와 액션 호출은 관문의 RPC 가 맡는다. 관문의 바탕은 srf-viz 의 `srf_viz::web` (`../../libs/srf-viz/src/web/`) 이고,
이 폴더는 분리수거 로봇만의 **플러그인과 RPC** 를 더할 뿐이다.

## 실행

```bash
./run-viz-web.sh                      # 빌드하고 (./build.sh viz-web), pak.local:9000 에 붙어, http://localhost:8080/ 을 연다
SRF_RECYCLING_WS_VIZ_HOST=192.0.2.203 ./run-viz-web.sh
./stop-viz-web.sh                     # srf_recycling_ws_viz_web 프로세스에 INT → 3 s 뒤 KILL
```

| 환경 변수 (`run-viz-web.sh`) | 기본 | 뜻 |
|---|---|---|
| `SRF_RECYCLING_WS_VIZ_HOST` | `pak.local` | 로봇 주소 |
| `SRF_RECYCLING_WS_VIZ_PORT` | `9000` | 로봇의 SRF 포트 |
| `SRF_RECYCLING_WS_VIZ_WEB_PORT` | `8080` | 브라우저가 붙는 포트 |
| `SRF_RECYCLING_WS_VIZ_PEER_PORT` | `9100` | PC 프로그램 (`object-detector`, `run-cartographer.sh`) 과 로봇이 이 관문에 붙는 포트 (0 = 끔) |
| `SRF_RECYCLING_WS_VIZ_WEB_BIND` | `0.0.0.0` | 듣는 주소 (같은 망의 다른 기기에서도 열린다) |

나머지 인자는 실행 파일로 넘어간다. 실행 파일의 인자: `--server HOST:PORT` · `--port` · `--bind` · `--peer-port` · `--config APP_YAML` · `--security on|off` · `--key-file FILE` · `--server-key KEY` (목록에 있는 App 만 받는 로봇의 공개 키) · `--www DIR`.
실행 파일 자리: `$SRF_BUILD_DIR/viz/web/srf_recycling_ws_viz_web` (Linux `../../libs/srf/build/…`, macOS `../../libs/srf/build-mac/…` — `paths.sh`).

시뮬레이터와 함께: `./run-simulator-vizweb.sh` (시뮬레이터 :9000 + 웹 :8080, 로그 `/tmp/srf_recycling_ws_simulator_vizweb.log`);
검출 서버까지: `./run-simulator-vizweb-ai.sh` (끄기 `./stop-simulator-vizweb-ai.sh`). `./stop-simulator.sh` 는 웹 Viz 도 끈다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `viz/web/main.cpp` | 플러그인 등록 · 이어 줄 토픽 · RPC (아래) |
| `viz/web/CMakeLists.txt` | `-DSRF_VIZ_WEB_PROJECT_DIR=<이 폴더>` 로 srf 빌드에 끼운다 (`build.sh` 의 `build_viz_web`) |
| `viz/web/www/plugins/*.js` | 프로젝트 플러그인. srf 바탕의 `www` 보다 먼저 찾는다 |

## 화면 — 가운데 탭 (view)

| 탭 | 어디 것 | 하는 일 |
|---|---|---|
| Map · 3D | srf-viz (`app.js`) | 2D 지도 · 3D 장면 (로봇 · 라이다 · 길 …) |
| Map Editor | srf-nav `mapeditor` | 지도 칸 칠하기 · 저장 |
| **Camera** | (realsense-srf) | 손목 D435 의 색 · 깊이 · 점구름 — [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) 웹 플러그인의 Camera 탭 |
| **MoveIt** | `moveit.js` | 끌어서 팔의 목표 자세 정하기 |
| **미션-마커** | `mission.js` | 수거함 구역, 다가갈 자리, 출발점 (`robot_home`), 칸, 통로, 탐색 지점을 지도에 놓고 지도의 `markers` 에 저장; 칸 단위 길 계획, 미리 보기, 이동 |

## 화면 — 오른쪽 패널

| 패널 | 어디 것 | 하는 일 |
|---|---|---|
| SLAM | srf-nav `slam` | 지도 만들기 · 충돌 감시 |
| 지도 | srf-map `maps` | 저장된 지도 열기 · 저장 · 삭제 · 복사 |
| Navigation | srf-nav `navigation` | goal 보내기 · 취소 |
| Teleop | srf-teleop `teleop` | 손으로 몰기 |
| Diagnostics · Apps | srf-viz `diagnostics` · `apps` | 진단 항목 · 붙어 있는 App |
| TF · Odometry | srf-tf `tf` · srf-localization `odometry` | 프레임 나무 · 바퀴 odometry |
| 지도 마커 · 구역 | srf-map `markers` | 마커와 구역 고치기 |
| 스케줄 | srf-scheduler `scheduler` | 정한 시각에 액션 goal |
| Resources | srf-system-agent `resources` | CPU · RAM · 온도 등 |
| *OpenCR* | `../../libs/opencr-srf/viz/web` | 보드 상태 (`diagnostics` "OpenCR"): 배터리 (3S 9.6–12.6 V, 대강의 %) · 바퀴 온도와 전류 · 마지막 오류 · 연결 횟수 · 켜진 시간, 버저 Beep |
| *LDS-03* | `../../libs/lds03-srf/viz/web` | 라이다 상태 (`diagnostics` "LDS-03"): scan 수 · 깨진 패킷 · scan 나이, 가장 새 `scan` 의 둥근 그림 |
| *RealSense* | `../../libs/realsense-srf/viz/web` | 카메라 상태 (`diagnostics` "RealSense D435"): 색 / 깊이 fps 와 프레임 나이 · 프레임 수 · 시리얼 · 펌웨어; 손목 깊이 다듬기 (`depth_processor`): 단계마다 켜고 끄기 (가림, 거리, 바닥 맞춤, 몸, 구멍 채우기) 와 이 프레임의 바닥 보정 · 채운 픽셀 |
| **MoveIt** | `moveit.js` | HOME · STOW 자세, Plan · Execute · Cancel, planner 와 controller 고르기, 궤적 훑어보기 (`moveit/*` RPC) |
| **Manipulator** | `manipulator.js` | 관절 슬라이더 (joint1–4 · 그리퍼), 전체 또는 관절마다 토크, E-STOP, 자세, 지금 값 복사, 손으로 움직인 팔 적기 (0.1 s 마다 한 줄) |
| **분리수거** | `recycle.js` | 분리수거 · 중지 · 중지하고 처음 위치로, 미션 정책 고르기 (`recycle/policies`), VLA 가 실패했을 때 할 일, 검출 보기, 상태 (`recycle/status`), 검출 줄과 VLA 줄 |
| **미션** | `mission.js` | 스킬 목록, 상태와 쓰는 자원 (`skills/status`), 스킬 하나 돌리기 (`recycle/start {skill}`) · 멈추기 (`skills/stop`) |
| **VLA** | `vla.js` | 쥐는 방법 (정해진 동작 · VLA 서버; cloude-ai 도 목록에 있지만 정해진 동작으로 집는다) · 서버와 모델 고르기 (`vla_pilot/model`), 마지막 결과 · 요청 · 통계 |

굵은 것은 이 폴더의 플러그인이다 (`main.cpp` 의 `registry.add`). *기운 글씨* 는 하드웨어 드라이버의 패널이다: `main.cpp` 가 드라이버마다 `register_web_plugin(registry)` 를 부르고, `CMakeLists.txt` 가 드라이버의 `viz/` 폴더를 더하고, 플러그인의 `configure()` 가 드라이버 자신의 `viz/web/www` 를 내준다 (드라이버 README 의 "Viewer plugins"). 나머지 패널은 표에 적힌 라이브러리의 `viz/web` 폴더에서 온다 (예: `srf_nav::viz::register_web_plugins`).

## 관문이 하는 일 (`main.cpp`)

이어 주는 토픽 (바탕의 기본 토픽에 더해): `arm_status` · `map_name` · `moveit_status` · `moveit_state` · `moveit_target_pose` · `moveit_arm` · `moveit_path` ·
`recycle/status` · `object_detector/seen` · `vla_pilot/status` · `recycling/truth` (시뮬레이터의 정답) · `camera/color/image_raw` · `camera/depth/image_rect_raw`.

RPC (브라우저 → 관문 → 로봇의 서비스 또는 액션):

| RPC | 로봇 쪽 |
|---|---|
| `moveit/send_goal` · `moveit/cancel` · `moveit/scrub` | MoveIt 액션 · 서비스 `move_group/scrub` |
| `arm/set_torque` · `arm/set_torque_joints` · `arm/stop` · `arm/reset` · `buzzer` | 같은 이름의 서비스 |
| `recycle/start` | 액션 `recycle` 의 goal (명령 문장 또는 `{skill, …}`) |
| `recycle/stop` | Trigger 서비스 |
| `nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` · `recycle/policies` · `skills/stop` · `vla_pilot/model` | JSON 글을 주고받는 서비스 |

웹 Viz 는 AI 서버 (검출 · VLA) 에 바로 붙지 않는다. 노드가 서버의 상태와 통계를 재서 `*/status` 토픽으로 낸다.
