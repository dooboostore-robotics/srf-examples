[English](README.md) · 한국어

# data-maker — 검출기 학습 데이터

목표: 검출기 (`ml/detector/train.py`) 가 배울 **그림 + 정답 네모** 를 모은다.
그림은 두 곳에서 오고, 라벨은 도구 하나로 붙인다. 셋 다 같은 **세션 폴더 형식** 을 쓰므로, 어느 쪽 그림이든 같은 라벨러와 같은 내보내기를 거쳐 학습 데이터가 된다.

| 부분 | 하는 일 | 코드 |
|---|---|---|
| **maker** (PC, Qt 앱) | 진짜 로봇 (또는 시뮬레이터) 에 붙어 정해진 차례로 움직이며 D435 색 · 깊이 (· 파이카메라) 를 저장한다 | `data-maker/maker/` |
| **engines/engine-pi** | maker 가 붙는 로봇 쪽의 작은 엔진 (라이다, 지도, Nav2, MoveIt 끔) | `data-maker/engines/engine-pi/` |
| **engines/engine-simulator-detector** | 시뮬레이터에서 그림 + 정답 라벨을 한 번에 만든다 (로봇 없이) | `data-maker/engines/engine-simulator-detector/` |
| **labeler** (웹) | 세션 그림에 bbox 라벨을 붙이고 학습 데이터셋 (train/val/test) 으로 내보낸다 | [data-studio](https://github.com/dooboostore-robotics/data-studio) (`libs/data-studio`), `data-maker/run-labeler.sh` 로 켠다 |

왜 이렇게 나누나: 시뮬레이터 그림은 정답이 거저 나오지만 진짜 사진과 다르게 생겼고, 진짜 사진은 손으로 라벨을 붙여야 한다.
세션 형식이 같으니 둘을 섞어 한꺼번에 내보낼 수 있다 (`data-studio export --session sim real …`).

```text
maker ──┐                       ┌─ 라벨러 (검토·고치기) ─┐
        ├─ 세션 폴더 ───────────┤                          ├─ export → artifacts/datasets/data-maker/<이름>/{train,val,test}
engine- │  (session.json ·      └──────────────────────────┘                 └→ ml/detector/train.py
simulator┘  frames.jsonl · 그림)
```

---

## 1. maker — 진짜 로봇 사진 모으기

`srf_recycling_ws_data_maker` (Qt 앱). 로봇의 SRF 서버 (기본 `127.0.0.1:9000`) 에 붙어,
로봇을 조금씩 움직이고 **멈춘 뒤에** 그림을 한 장 저장한다. 한 장씩 손으로 찍는 대신 고르게 벌어진 각도들을 모으려고 만들었다.

### 돌리기

```bash
# PC: 빌드 + 실행 (Pi 의 엔진 pak.local:9000 에 붙는다)
./build.sh data-maker
./data-maker/run-maker.sh                            # = data-maker/maker/run-maker.sh
SERVER=192.0.2.203:9000 ./data-maker/run-maker.sh     # 주소를 바꿀 때
PI_CAMERA=0 ./data-maker/run-maker.sh                # 파이카메라 없이 (--no-pi)
./data-maker/stop-maker.sh
```

`run-maker.sh` 의 환경 변수: `ROBOT` (기본 `pak.local:9000`) · `OUT` (기본 `artifacts/data-maker`) · `PI_CAMERA` (1 이 아니면 → `--no-pi`) · `SETTLE_SEC` (`--settle`).

> 주의 (지금 코드 그대로): `run-maker.sh` · `stop-maker.sh` 는 실행 파일을 `build/srf_recycling_ws_data_maker` 에서 찾는다.
> macOS 에서는 `build.sh` 가 `build-mac/` 에 만들어서 이 스크립트로는 안 켜진다 → macOS 에서는 실행 파일을 바로 돌린다:
> `./build-mac/srf_recycling_ws_data_maker --server pak.local:9000 --out artifacts/data-maker`

시뮬레이터로 시험하기:

```bash
./run-simulator.sh                                   # 로봇 서버 :9000
./build-mac/srf_recycling_ws_data_maker --server 127.0.0.1:9000 --out /tmp/dm --no-pi   # Linux 는 build/
```

짧은 자동 시험 (끝나면 앱이 닫힌다, CI 처럼):

```bash
./build-mac/srf_recycling_ws_data_maker --server 127.0.0.1:9000 --out /tmp/dm-smoke --session smoke \
  --forward-distance 0.2 --forward-count 2 --yaw-count 2 --yaw-deg 10 --no-pi --auto-start --exit-when-done
```

### 지금 파이카메라에서는 아무것도 안 나온다

maker 는 `pi_camera/image_raw` 를 받는데, **지금의 엔진 (`engine/`) 에도 시뮬레이터 (`simulator/`) 에도 이 토픽을 내는 코드가 없다.**
기본 (`pi_required = true`) 이면 20 초 뒤에 "Pi camera 프레임이 없다" 로 연결이 실패한다. 그러니 지금은 **`--no-pi` (또는 `PI_CAMERA=0`) 로 D435 만 저장** 한다.

### 로봇 쪽: data-maker 엔진 (Pi)

목표: 데이터를 모으는 데는 주행, 팔, 카메라만 있으면 된다. 라이다, 지도, Nav2, MoveIt, 충돌 감시를 끄면 Pi 가 가볍고 maker 가 팔을 바로 움직일 수 있다.

```bash
./data-maker/run-engine.sh      # = data-maker/engines/engine-pi/run-engine.sh
./data-maker/stop-engine.sh
```

- 같은 로봇 엔진 실행 파일 `build/srf_recycling_ws_real` 을 `--profile data-maker` 로 켠다 (`engine/run.cpp` 의 `data_maker` 갈래: 라이다, SLAM, 지도, Nav2, MoveIt, 충돌 감시, 자원 감시 끔; 팔, 상태, D435 켬).
  실행 파일이 없으면 먼저 `./build.sh robot`. (`./build.sh data-engine` 도 같은 `srf_recycling_ws_real` 을 만든다. CMake 에 `srf_recycling_ws_data_engine` target 도 있지만 스크립트는 쓰지 않는다.)
- 9000 포트를 이미 쓰고 있으면 멈춘다 → 보통 엔진을 먼저 꺼야 한다.
- D435 기본값: 640x360 · 15 fps · 색 / 깊이를 2 Hz 로 낸다 (`CAMERA_FPS` · `CAMERA_WIDTH` · `CAMERA_HEIGHT` · `CAMERA_RATE` · `CAMERA_DEPTH_RATE` · `THREADS`).
- 스크립트는 `--pi-camera-*` 인자와 `SRF_RECYCLING_WS_PI_CAMERA_COMMAND` (=`data-maker/pi_camera_rpicam.sh`) 도 넘긴다. **엔진은 이제 이 인자를 모른다: 쓰는 법을 찍고 멈춘다 (종료 코드 2). 그래서 이 스크립트로는 엔진이 안 켜진다.** 스크립트를 고칠 때까지는 엔진을 바로 돌린다: `./build/srf_recycling_ws_real --profile data-maker`.
- 이 스크립트는 **Pi 에 소스가 있을 때** 의 것이다. `tools/cross/deploy-pi.sh` 로 배포한 pak (`~/srf-robot`) 에는 `data-maker/` 가 없으니, 거기서는 같은 프로필을 이렇게 켠다:
  `cd ~/srf-robot/examples/recycling-ws && ./run.sh --profile data-maker`.
- 보통 엔진 (`--profile full`) 에 붙어도 되지만, 그러면 충돌 감시와 MoveIt 도 같이 돈다.

### 단계 (기본값)

시작하면 팔이 **front** (주행 자세: stow 에서 j4 만 들어 손목 D435 가 앞 아래로 24° 쯤 본다) 로 가고, 아래 차례로 찍는다.
번호 = 폴더 이름 = 자동 차례 (`DataMaker::build_phases`, `data-maker/maker/data_maker.cpp`).

| # | 폴더 | 움직임 | 그림 수 |
|---|---|---|---|
| 1 | `01_forward` | `--forward-distance` (1.5 m) 를 나눠 앞으로 | `--forward-count` (5) |
| 2–9 | `02_front_left` … `09_top_right` | 팔 자세 front · low · middle · top 마다 joint1 을 왼쪽 / 오른쪽으로 `--yaw-deg` (30°) 까지 나눠 돌린다 | `--yaw-count` (5) 씩 |
| 10 | `10_forward_more` | `--approach-distance` (0.5 m) 더 앞으로 | `--forward-count` (5) |
| 11–12 | `11_base_right` · `12_base_left` | 바퀴로 몸을 오른쪽 / 왼쪽으로 `--yaw-deg` 까지 돌며 찍고, **찍지 않고** 가운데로 돌아온다 | `--yaw-count` (5) 씩 |
| 13–18 | `13_top-lookdown_left` … `18_top-forward-lookdown_right` | top-lookdown · middle-forward-lookdown · top-forward-lookdown 자세에서 왼쪽 / 오른쪽 | `--yaw-count` (5) 씩 |

끝나면 팔을 **stow** 로 접고 세션을 닫는다.

- 그림마다: 목표에 닿기 → `--settle` (0.6 s) 동안 가만히 → 저장. 닿았는지는 바퀴는 `odom` 으로 쌓은 거리 / 각도로, 팔은 `joint_states` 로 본다.
- 바퀴가 2.5 s 동안 안 움직이거나 (막힘) 그림 한 장에 20 s 넘게 걸리면 멈추고 `result.json` 에 실패를 적는다.
- 팔이 관절 허용 오차 안에 못 들었어도 많이 벗어나지 않았으면 경고만 하고 실제 관절 값으로 찍는다 (`frames.jsonl` 에 적힌다).
- 파이카메라 그림은 몸이 움직이는 단계 (전진, 몸 돌리기) 에서만 저장한다. 팔만 돌면 파이카메라에 보이는 것은 그대로다.
- `--arm-count` 는 `session.json` 에 적히기만 하고, 지금 단계 짜임은 쓰지 않는다.

### 화면

- **● 시작**: 세션을 열고 팔을 front 로 옮긴 뒤 단계 버튼을 기다린다. **단계 버튼** (위의 18 개, 번호 = 자동 차례) 은 그 단계만 돌린다.
- **전체 자동**: 18 단계를 차례로 돌리고 stow 로 접은 뒤 닫는다. **⏸ 일시정지 / P**: 멈춘 동안 손으로 방향을 고치고 이어 가도 남은 거리와 각도는 그대로다.
- **■ 중지**: 멈추고 세션을 닫는다 (`result.json`).
- **수동 주행**: W/S 앞 / 뒤 · A/D 돌기 · Q/Z 빠르게 / 느리게 · Space 멈춤 (`cmd_vel_teleop` 으로 보낸다).
- **팔 자세** 표: stow · front · low · middle · top · footer · *-lookdown · *-forward-lookdown (자세 14 개, 도 단위). 고치면 `<출력 폴더>/poses.json` 에 저장되고 다음에도 쓴다. "이동" · "현재 자세 저장".
- **수동 팔**: 1–5 로 관절을 고르고 ↑/↓ 로 움직인다, 관절마다 "리셋" (서보 다시 켜기 — `arm/reset`).
- 세션이 열려 있는 동안 설정은 잠긴다.

### 저장 형식

데이터는 **maker 를 돌리는 컴퓨터** 에 저장된다 (`--out`, 기본 `artifacts/data-maker`).

```text
artifacts/data-maker/session_YYYYmmdd_HHMMSS/
├── session.json        앱 · 로봇 주소 · topic · 단계 목록 · 설정 · 팔 자세
├── frames.jsonl        그림마다 한 줄
├── result.json         끝남/실패 · 글 · 그림 수
├── 01_forward/
│   ├── rs_color/0001.jpg        D435 색 (로봇이 JPEG 로 보내면 받은 바이트 그대로)
│   ├── rs_depth/0001.png        16 비트 PNG, 단위 mm (0 = 없음)
│   ├── rs_depth_vis/0001.jpg    사람이 보기 좋게 색을 입힌 깊이 (0.2 m 파랑 → 3.0 m 빨강)
│   └── pi_color/0001.jpg        파이카메라 (있을 때만)
└── 02_front_left/ …
```

`frames.jsonl` 한 줄의 칸: `index` · `phase` · `phase_title` · `phase_index` · `phase_step` · `phase_count` · `time` ·
`rs_color` · `rs_depth` · `rs_depth_vis` · `pi_color` (없으면 빈 글) · `depth_stats{min_mm,max_mm,valid_ratio}` · `stamp{…}` · `size{…}` ·
`odom{x,y,yaw}` · `path_m` · `target{distance_m | joints,yaw_deg}` · `joints{…}`.

### 인자 (`--help`)

| 인자 | 기본 (코드의 `Options`) | 뜻 |
|---|---|---|
| `--server HOST[:PORT]` | `127.0.0.1:9000` | 붙을 App |
| `--out DIR` | `artifacts/data-maker` | 출력 폴더 |
| `--session NAME` | `session_<날짜>_<시각>` | 세션 폴더 이름 (있으면 `_2` 를 붙인다) |
| `--forward-distance M` | 1.5 | 1 단계의 전진 거리 |
| `--approach-distance M` | 0.5 | 10 단계의 더 가는 거리 |
| `--forward-count N` | 5 | 전진 단계마다 그림 수 |
| `--yaw-deg DEG` / `--yaw-count N` | 30 / 5 | 좌우 단계의 각도 / 그림 수 |
| `--speed MPS` | 0.12 | 전진 속도 한도 |
| `--settle SEC` | 0.6 | 그림마다 찍기 전에 가만히 있는 시간 |
| `--color-topic` · `--depth-topic` · `--pi-topic` | `camera/color/image_raw` · `camera/depth/image_rect_raw` · `pi_camera/image_raw` | 받는 토픽 |
| `--no-pi` | — | 파이카메라 없이 한다 |
| `--auto-start` · `--exit-when-done` | — | 창이 열리면 전체 자동 · 끝나면 나가기 (시험용) |

(`--help` 의 글에는 `--speed` 0.05 · `--settle` 1.0 이라고 되어 있어 코드의 기본값과 다르다. 표는 코드의 값이다.)

### maker 가 로봇에게 바라는 것

- 토픽: `camera/color/image_raw` · `camera/depth/image_rect_raw` (16UC1) · `odom` · `joint_states`. 명령: `cmd_vel_teleop` (바퀴) · `arm_joint_command` (팔).
- 서비스: `controller_manager/switch_controller` (꼭 필요 — 시작할 때 `arm_command_controller` 를 켜고 `joint_trajectory_controller` 를 끄고, 끝나면 되돌린다) · `arm/set_torque` (없으면 넘어간다) · `arm/reset` (리셋 버튼).

---

## 2. engine-simulator-detector — 시뮬레이터 그림 + 정답

```bash
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
# → artifacts/data-maker/engines/engine-simulator-detector/sim_v13/
```

자세히: [engines/engine-simulator-detector/README.md](engines/engine-simulator-detector/README_KO.md).

## 3. labeler — 라벨 붙이기와 내보내기

```bash
./data-maker/run-labeler.sh              # → http://127.0.0.1:7860/   끄기: ./data-maker/stop-labeler.sh  (처음 돌릴 때 libs/data-studio/.venv 를 만든다)
```

라벨러는 **`artifacts/data-maker/labeling/` 아래의 세션만** 연다.
- 시뮬레이터 세션 (`engines/…`) 은 라벨러의 **가져오기** 로 `labeling/` 에 복사한다 (원본은 그대로).
- maker 세션은 처음부터 `labeling/` 에 저장하거나 (`OUT=artifacts/data-maker/labeling ./data-maker/run-maker.sh`) 거기로 옮긴다. 가져오기는 `engines/` 아래의 세션만 받는다.

라벨러는 따로 서는 도구 [data-studio](https://github.com/dooboostore-robotics/data-studio) 다. `run-labeler.sh` 가 이 앱의 종류 (`ml/detector/train.py` 에서 읽는다, 낱말 별명은 `labeler-aliases.json`), 세션 폴더와 데이터셋 폴더, 검출 서버 (`--detect-url`) 를 넘긴다. 두 수집기가 쓰는 세션 폴더 형식은 data-studio 의 [세션 형식](https://github.com/dooboostore-robotics/data-studio/blob/main/docs/session-format_KO.md) 이다.

## 4. VLM 학습 문답 만들기 (골라서)

```bash
./data-maker/make-vlm-data.sh artifacts/datasets/data-maker/v1     # → artifacts/datasets/data-maker/v1-vlm/{train,val,test}.jsonl
```

라벨러가 내보낸 데이터셋에서 `srf_recycling_ws_real_steps` (없으면 이 스크립트가 빌드한다) + `ml/vlm/vqa.py` 로 VLM 학습 jsonl 을 만든다 (`ml/.venv` 필요).

> 주의 (지금 코드 그대로): 맨 위 `CMakeLists.txt` 에 `srf_recycling_ws_real_steps` target 이 없어서 지금은 빌드 단계에서 실패한다.
