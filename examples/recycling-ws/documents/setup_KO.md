[English](setup.md) · 한국어

# 새 컴퓨터 준비 — PC · pa200 · pak

목표: 처음 하는 사람이 이 문서만 따라 해도 **빌드 · AI 서버 · 시뮬레이터 시험 · 로봇 배포** 가 된다.
주소와 무선: [network.md](network_KO.md). 모든 명령은 `examples/recycling-ws/` 에서 한다.

| 컴퓨터 | 맡은 일 | 할 단계 |
|---|---|---|
| **PC** (개발용, Linux 또는 macOS) | 빌드 · 시뮬레이터 · 웹 viz · data-maker · pak 크로스 빌드와 배포 · AI 서버 (필요하면) | 1 – 7 |
| **pa200** (GPU 서버) | 검출 서버 `:8768` · VLA 서버 `:8766` · 학습 | 1 · 2 · 4 · 5 · 6 (빌드는 필요 없다) |
| **pak** (로봇, Raspberry Pi) | 로봇 엔진만. **소스 없음** — PC 가 크로스 빌드한 실행 파일을 받는다 | 7 (PC 에서 한다) |

pak 에 소스를 두지 않는 까닭: Pi 에서 빌드하면 느리고, 여기저기서 고친 코드가 갈라진다. 코드는 PC 에서 고쳐 git 으로 옮기고 (pa200 은 `git pull`), pak 은 PC 가 만든 것만 받는다.

## 1. 먼저 깔 것 (Ubuntu 24.04)

```bash
sudo apt install -y build-essential cmake ninja-build pkg-config git rsync curl \
  qt6-base-dev libgl1-mesa-dev libegl1-mesa-dev libx11-dev libxkbcommon-x11-0 libxcb-cursor0
curl -LsSf https://astral.sh/uv/install.sh | sh      # venv 스크립트가 uv 를 쓴다 (ml/vla 에는 꼭 필요)
```

- CMake 3.25 이상, C++20 컴파일러 (`CMakeLists.txt`). CMake 4 면 `build.sh` 가 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` 를 저절로 붙인다.
- 시뮬레이터와 data-maker 에는 Qt6 Widgets 가 필요하다 (`build.sh` 가 `pkg-config Qt6Widgets` 로 본다).
- 로봇 빌드에는 librealsense2 + libjpeg 가 있을 때만 D435 카메라가 들어간다 (없으면 카메라 없이 빌드된다).
- pak 용으로 크로스 빌드하는 PC 에는 **Docker** 가 있어야 한다 (`tools/cross/build-pi.sh`).
- GPU 컴퓨터는 `nvidia-smi` 가 되어야 한다. venv 스크립트가 그것으로 CUDA 판을 고른다.
- macOS 에서도 빌드된다. 결과는 `build/` 대신 `build-mac/` 에 놓인다 (`paths.sh`).

## 2. 소스

```bash
git clone git@github.com:dooboostore-robotics/srf-examples.git && cd srf-examples
git submodule update --init             # libs/: srf 라이브러리와 하드웨어 드라이버
cd examples/recycling-ws
```

## 3. 빌드 · 시험 (PC)

```bash
./build.sh            # PC: robot + tools + simulator + viz-web   (Pi 에서는: robot + tools)
./run-tests.sh        # srf 와 이 폴더의 시험
```

| `./build.sh <target>` | 만드는 것 |
|---|---|
| `robot` | `srf_recycling_ws_real` (로봇 엔진) |
| `simulator` (PC) | `srf_recycling_ws_simulator` · `_object_detector` · `_cartographer` · `_slam_trial` · `_snapshot` · `_dataset` · `_vla_demos` · `_data_maker` |
| `viz-web` (PC) | `srf_recycling_ws_viz_web` (→ `../../libs/srf/build/viz/web/`) |
| `data-maker` (PC) | `srf_recycling_ws_data_maker` |
| `data-engine` | `robot` 과 같다 (data-maker 용은 같은 실행 파일에 `--profile data-maker` 를 준다) |
| `tools` | `srf` 명령 (bag · 토픽) |
| `tests` | 시험 실행 파일 |

빌드 폴더: Linux 는 `build/` · `../../libs/srf/build/`, macOS 는 `build-mac/` · `../../libs/srf/build-mac/`. 나란히 돌릴 수는 `SRF_RECYCLING_WS_JOBS`, 빌드 전에 `git pull` 하려면 `SRF_RECYCLING_WS_PULL=1`.

## 4. 파이썬 환경 (venv) — 컴퓨터마다 한 번

venv 는 git 에 없다. 일마다 따로 둔다 — torch · lerobot 의 버전이 달라 하나를 같이 쓸 수 없다.

| venv | 만들기 | 쓰는 곳 |
|---|---|---|
| `tools/.venv` | `./tools/setting-venv.sh` (`--cpu` · `--cuda`) | 검출 서버 `tools/detect_server.py` `:8768` |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` (uv 필요, lerobot 0.7.0 · torch 2.15.0 cu128) | VLA 서버 `tools/vla_server.py` `:8766` · SmolVLA 학습 `ml/vla/train-smolvla.sh` |
| `ml/.venv` | `./ml/setting-venv.sh` (`--cpu` · `--cuda`) | 검출기 학습 `ml/detector/train.py` · 시뮬레이터 데이터 정리 (`engine-simulator-detector/run.sh`) · `make-vlm-data.sh` |
| `libs/data-studio/.venv` | `./data-maker/run-labeler.sh` 를 처음 돌릴 때 생긴다 | 라벨러 ([data-studio](https://github.com/dooboostore-robotics/data-studio); `ml/.venv` 가 있으면 그 torch 를 빌려 쓴다 — 디스크를 아끼려면 `ml/.venv` 를 먼저 만든다) |

### 검출기의 GPU — `tools/.ort-cuda12`

목표: 검출기를 GPU 로 돌린다. 지금 받아지는 onnxruntime-gpu 는 CUDA 13 을 찾는데 같은 venv 의 torch 는 CUDA 12 를 쓴다. 그대로 두면 **아무 말 없이 CPU 로 내려간다.**
그래서 CUDA 일 때 `tools/setting-venv.sh` 가 onnxruntime-gpu **1.26.0 (CUDA 12 용)** 을 `tools/.ort-cuda12` 에 따로 깐다.
`ml/common/devices.py` 의 `use_cuda12_onnxruntime()` 은 이 폴더가 있으면 그것을 먼저 쓴다 (git 에 없으니 컴퓨터마다 깔아야 한다).

```bash
# 전에 만든 venv 에 이것만 더할 때
uv pip install --python tools/.venv/bin/python --target tools/.ort-cuda12 --no-deps onnxruntime-gpu==1.26.0
```

CPU 로 내려가면 `artifacts/logs/detect_server.log` 에 `[detector] … 실행 실패 → cpu` 가 나온다.

### (골라서) AI API 관문 — `tools/cloude`

AI 관문을 손으로 써 볼 때만 필요하다 (지금 엔진은 부르지 않는다): `cp tools/cloude/.env.example tools/cloude/.env` 로 만들어 키 · 모델 · 시간당 한도를 채우고 `./tools/run-cloude.sh` (`:8769`, 끄기는 `./tools/stop-cloude.sh`).
`tools/.venv` 가 없으면 시스템의 `python3` 로 돈다.

## 5. 모델 · 데이터 — git 에 없다, 가진 컴퓨터에서 복사한다

| 무엇 | 자리 | 읽는 쪽 |
|---|---|---|
| 검출기 | `artifacts/models/detector/<이름>/detector.onnx` (+ `classes.json` …) | `tools/detector.py` — `detector.onnx` 가 든 폴더는 모두 고를 수 있는 모델이다 |
| SmolVLA 체크포인트 | `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model` | `tools/vla_server.py` — 모델 이름은 `<run>/<step>` |
| Hugging Face 캐시 | `artifacts/ml/hf-cache` | `tools/run-vla.sh` 가 `HF_HOME` 으로 쓴다 (`HF_HUB_OFFLINE=1`) |
| 모델 고르기 | `artifacts/srf_recycling_ws/configs/ml/model.json` (git 에 있음) | 엔진 — viz 에서 고르면 로봇이 고쳐 쓴다 |
| SAM 체크포인트 (라벨러) | `artifacts/models/sam2/…` · `artifacts/models/sam/…` | [data-studio README](https://github.com/dooboostore-robotics/data-studio/blob/main/README_KO.md) |

```bash
R=pa200@pa200.local:<pa200 의 recycling-ws 경로>
rsync -a $R/artifacts/models/detector/ artifacts/models/detector/
rsync -a $R/artifacts/ml/hf-cache/ artifacts/ml/hf-cache/
rsync -a $R/artifacts/ml/vla/runs/smolvla-v12/checkpoints/020000/ artifacts/ml/vla/runs/smolvla-v12/checkpoints/020000/   # 필요한 step 만
```

지금의 `model.json`: 검출기 `obb_40k` · VLA `smolvla-v12/020000`, 주소 `http://127.0.0.1:8766/act` (이 컴퓨터 — pak 에서는 viz 에서 `pa200` 서버를 고른다). 서버 컴퓨터에 이 이름의 폴더가 있어야 한다.

## 6. AI 서버 켜기 (pa200, 시험할 때는 PC)

```bash
./run-ai-servers.sh            # 검출 :8768 (= tools/run-all.sh → tools/run-detect.sh)   끄기: ./stop-ai-servers.sh
./run-vla-server.sh            # VLA :8766 (= tools/run-vla.sh; 모델은 엔진이 /load 로 올린다)   끄기: ./stop-vla-server.sh
./status-ai-servers.sh         # 검출 상태 (VLA 까지: ./tools/ai-sidecars.sh status detect vla)
curl -s http://127.0.0.1:8768/health      # models · loaded
curl -s http://127.0.0.1:8766/health      # models (<run>/<step>) · loaded · loading
```

- 서버는 `0.0.0.0` 에서 듣는다 (`SRF_RECYCLING_WS_AI_BIND`). VLA 포트: `SRF_RECYCLING_WS_VLA_PORT`. 로그는 `artifacts/logs/*.log`, pid 는 `artifacts/run/*.pid`.
- 검출 서버에는 기본 모델이 없다. 부르는 쪽이 `POST /detect/<model>` 로 고른다 (`object-detector` 는 `model.json` · viz 에서 고른 것을 쓴다).
- 모델은 viz 의 Object Detector · VLA 패널에서 바꾼다 (분리수거 탭에도 같은 줄이 있다). 노드가 서버에 묻고 `model.json` 에 적는다.

## 시뮬레이터에서 시험하기 (PC)

```bash
./run-simulator-vizweb-ai.sh                 # 검출 :8768 + 시뮬레이터 :9000 + 웹 viz :8080 → http://localhost:8080/
./stop-simulator-vizweb-ai.sh
SRF_MISSION_POLICY=vla-local ./run-simulator-vizweb.sh     # 다른 정책으로 (검출 서버는 따로 켠다)
```

- 물체는 따로 도는 프로그램이 찾는다: 다른 터미널에서 `./run-object-detector.sh --sim` 을 돌린다. 없으면 미션이 물체를 못 본다. 검출 주소는 `--detect-url` 이나 `SRF_RECYCLING_WS_DETECT_URL` (기본 `http://127.0.0.1:8768/detect`).
- 미션 정책 `artifacts/srf_recycling_ws/configs/policy/mission/*.yaml`: `default` (정해진 동작으로 집기) · `vla` (pa200 의 VLA) · `vla-local` (이 PC 의 VLA `127.0.0.1:8766`). 기본은 `SRF_MISSION_POLICY` 에서 온다 (없으면 `default`). viz 의 분리수거 탭에서도 고를 수 있다.
- `--sim` 이면 검출이 진짜 로봇처럼 늦고 가끔 놓친다: `SRF_SIM_DETECT_LATENCY` (0.55 s) · `SRF_SIM_DETECT_DROP` (0.30) · `SRF_SIM_DETECT_FLIP` (0.08).

## 7. pak (로봇) 에 배포 — PC 에서

```bash
./tools/cross/build-pi.sh      # Docker 안에서 arm64 빌드 (처음에는 pak 의 librealsense2 를 ~/.cache/srf-cross/pi 로 가져온다)
./tools/cross/deploy-pi.sh     # pak:~/srf-robot/examples/recycling-ws/ 로 — 돌던 엔진은 다시 켜야 새것이 된다
# 한 번에 다: 커밋된 코드 (origin/main) 를 빌드 → 배포 → 엔진 다시 켜기 → 떴는지 확인
./tools/cross/ship-pak.sh [ref]
```

- `PI_HOST` (기본 `pak`, ssh 이름) · `PI_ROOT` (기본 `/home/pak/srf-robot`). `pak` 에 암호 없이 ssh 가 되어야 한다.
- 보내는 것: `build/srf_recycling_ws_real` (strip 한 것) · `bin/srf` · `engine/description/` · `artifacts/srf_recycling_ws/maps/` (있는 파일은 덮어쓰지 않는다) · `artifacts/srf_recycling_ws/configs/` (pak 에서 고친 더 새 파일은 덮어쓰지 않는다) · `run.sh`.
- pak 에서 엔진 켜기: `cd ~/srf-robot/examples/recycling-ws && ./run.sh` (`ship-pak.sh` 는 로그를 `artifacts/logs/engine.log` 에 두고 켠다).
- 웹 viz 는 PC 에서 `./run-viz-web.sh` (pak.local:9000 에 붙는다), 물체 검출기는 `./run-object-detector.sh --server 127.0.0.1:9100 --detect-url http://pa200.local:8768/detect` 로 돌린다 (viz 를 거치니 로봇이 그림을 한 번만 보낸다).
- `ship-pak.sh` 는 엔진 로그에서 물체 검출기의 줄을 찾는다. 그 프로그램은 이제 PC 에서 돌기 때문에 엔진이 떠도 스크립트는 오류로 끝난다: pak 의 `artifacts/logs/engine.log` 를 본다.
- viz 가 바뀌었으면 `ship-pak.sh` 가 끝에 알려 준다.

## 8. SmolVLA 학습 (pa200)

```bash
VERSION=v11 STEPS=20000 BATCH=16 nohup ./ml/vla/train-smolvla.sh > artifacts/logs/train-smolvla.log 2>&1 &   # ssh 가 끊겨도 계속 돈다
# 기본은 VERSION=v11 (집기만 있는 형식). 옛 v10 형식이면 FORMAT=v10 을 더한다. 시범 데이터: artifacts/datasets/vla/<VERSION>
```

체크포인트는 2000 step 마다 `artifacts/ml/vla/runs/smolvla-<version>/checkpoints/<step>` 에 쌓이고, VLA 서버의 `/health` `models` 에 바로 나온다.
시범 데이터와 자세한 것: [ml/vla/README.md](../ml/vla/README_KO.md).
