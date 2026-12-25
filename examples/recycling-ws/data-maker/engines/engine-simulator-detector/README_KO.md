[English](README.md) · 한국어

# engine-simulator-detector — 시뮬레이터로 만드는 검출기 학습 데이터

목표: 로봇 없이 **그림 + 정답 네모** 를 많이 만든다. 시뮬레이터는 물체가 어디 있는지 다 알기 때문에 라벨이 거저다.
나온 것은 **data-maker 세션 형식** 이라, 진짜 로봇 사진과 같은 라벨러, 같은 `data-studio export` 를 거친다.

- 스크립트: `data-maker/engines/engine-simulator-detector/run.sh`
- 만드는 것: `simulator/tools/dataset.cpp` → `srf_recycling_ws_dataset` (창 없음; 없으면 스크립트가 `./build.sh simulator` 로 빌드한다)
- 세션으로 모으기 (아래 형식으로) 는 `ml/.venv` 의 파이썬이 한다 (없으면 멈춘다 — `./ml/setting-venv.sh`).

```bash
./data-maker/engines/engine-simulator-detector/run.sh
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
SESSION=sim_v13_custom JOBS=4 ./data-maker/engines/engine-simulator-detector/run.sh
FORCE=1 ./data-maker/engines/engine-simulator-detector/run.sh     # 같은 이름의 세션을 지우고 다시
DEPTH=0 ./data-maker/engines/engine-simulator-detector/run.sh     # 깊이 그림은 남기지 않는다
```

## 어떻게 하나

1. train · val · test 마다 그림 수를 `JOBS` 조각으로 나누고 `srf_recycling_ws_dataset` 을 나란히 돌린다 (장면 seed 는 train 11 · val 99 · test 123 에서 시작하고 조각마다 다르다 → 세 묶음이 절대 겹치지 않는다).
2. 조각의 결과를 세션 하나로 합친다. 단계 이름이 묶음을 정한다:
   train 은 `01_sim` ~ `08_sim` 에 나눠 담고, val → `09_sim`, test → `10_sim`.
   까닭: `data-studio export` 는 "단계 번호 % 10 == 8 → val, == 9 → test" 로 나눈다. 폴더를 그 규칙에 맞춰 골랐다.
3. 보이고, 네모가 있고, 30 % 넘게 가려지지 않은 물체만 남긴다. 모든 줄은 `source: auto` 다 (라벨러에서 검토 안 함 = 주황).

카메라는 손목 D435 (640x360) 하나다. 스크립트가 `--sensor` 를 넘기지 않아서 파이카메라 그림은 안 나온다.

## 나오는 것

`artifacts/data-maker/engines/<ENGINE_NAME>/<SESSION>/` (기본 `artifacts/data-maker/engines/engine-simulator-detector/sim_v1/`)

```text
session.json                       앱 · 버전 · 단계 · 설정 · 수
frames.jsonl                       그림마다: phase · odom · joints · scene
labels.jsonl                       그림마다: objects[] · markers[] · camera …
01_sim/rs_color/000001.png         색 (PNG)
01_sim/rs_depth/000001.png         DEPTH=1: 16 비트 mm, 진짜 D435 처럼 왼쪽 IR 자리에서 본 것 (색과 픽셀이 안 맞는다)
01_sim/rs_depth_aligned/000001.png DEPTH=1: 색에 맞춘 깊이 (구멍은 0)
…
09_sim/…  (val)   10_sim/…  (test)
```

`labels.jsonl` 의 물체 칸: `category` · `variant` · `bbox` · `visible` · `visible_ratio` · `score` · `lying` · `axis_deg` · `direction` (U/D/L/R) · `polygon` (보이는 윤곽) ·
3D 값 (`world` · `yaw` · `roll` …). 줄마다: `camera` (fx · fy · cx · cy · world_from_optical), `markers[]` (수거함 · AprilTag 의 정답), DEPTH=1 이면 `depth` · `depth_aligned` · `depth_camera`.
`axis_deg` 는 누운 물체와 상자 (`obstacle/…`) 에만 있다 — 선 원통에는 방향이 없다.

## 환경 변수

| 이름 | 기본 | 뜻 |
|---|---|---|
| `VERSION` | `v1` | 세션 이름의 기본값 (`sim_<VERSION>`) |
| `SESSION` | `sim_$VERSION` | 세션 폴더 이름 |
| `ENGINE_NAME` | `engine-simulator-detector` | 경로에 들어가는 엔진 이름 |
| `DATA_MAKER_DIR` | `artifacts/data-maker` | 위 폴더 |
| `TRAIN_COUNT` / `VAL_COUNT` / `TEST_COUNT` | 4000 / 300 / 300 | 그림 수 |
| `JOBS` | 모든 코어 | 나란히 돌리는 조각 수 |
| `DEPTH` | `1` | 깊이 그림을 남긴다 |
| `FORCE` | `0` | 1 이면 같은 이름의 세션을 지우고 다시 |
| `PYTHON` | `ml/.venv/bin/python` | 세션으로 모을 때 쓰는 파이썬 |

## 라벨러 · 학습으로

```bash
./data-maker/run-labeler.sh             # http://127.0.0.1:7860/ → 위의 "가져오기" 로 labeling/ 에 복사해 연다
```

라벨러는 `engines/` 의 원본을 바로 열지 않는다. **가져오기** 가 세션을 `artifacts/data-maker/labeling/<이름>` 으로 복사하고 그것을 고친다.
정답이 이미 맞으니, 원본에 바로 `data-studio export --all` 을 돌려 그대로 학습에 써도 된다:

```bash
../../libs/data-studio/.venv/bin/data-studio export \
  --session artifacts/data-maker/engines/engine-simulator-detector/sim_v13 \
  --out artifacts/datasets/data-maker/sim_v13 --all          # source=auto 라서 --all

ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/data-maker/sim_v13 \
  --out artifacts/ml/detector/runs/v13 --epochs 40
```

진짜 사진 세션 (`data-maker/maker`) 과 형식이 같으니 `--session` 에 둘을 같이 줄 수 있다.
