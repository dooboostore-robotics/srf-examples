[English](README.md) · 한국어

# ml — 로봇의 AI 모델을 만드는 곳

**목표**: 로봇 (Pi) 이 손목 카메라만으로 ① 캔, 페트병, 종이, 수거함을 찾고 ② 팔로 집는다.
모델이 무거워서 로봇이 아니라 **PC (GPU) 의 HTTP 서버** 에서 돈다. 우리 프로그램은 그림을 보내고 답만 받는다.
이 폴더는 그 모델을 **만드는** 쪽이다 (데이터 바꾸기 → 학습 → 평가 → ONNX). 서버는 `tools/` 에 있다.
개념 (왜 이렇게 나누었나) 은 [CONCEPTS.md](CONCEPTS_KO.md) 를 본다.

## 한눈에 — 모델과 지금 쓰이는 곳

| 모델 | 입력 → 출력 | 학습 코드 | 서버 (포트) | 부르는 쪽 |
|---|---|---|---|---|
| **검출기** (YOLO-OBB · YOLO-seg · CenterNet) | 그림 한 장 → 물체 네모 `[{category, label, bbox 0~1000, angle?}]` + AprilTag | `ml/yolo-obb/` · `ml/yolo-seg/` · `ml/detector/` | `tools/detect_server.py` (:8768) | `object-detector`, PC 프로그램 (항상) |
| **VLA** (SmolVLA) | 손목 색 + 깊이 + 팔 상태 값 9 개 + 지시 → 동작 묶음 `[v, w, j1~4, grip, done] × 50` | `ml/vla/` (lerobot) | `tools/vla_server.py` (:8766) | `vla_pilot` 노드 (정책 `pick.vla.enabled` 일 때) |
| **AI API 의 쥘 점** (Claude · OpenCode) | 손목 그림 + 상태 JSON → 쥐기 계획 JSON | 학습 없음 | `tools/cloude/cloude_ai_server.py` (:8769) | 없음 (집기 코드가 이제 묻지 않는다) |
| VLM (SmolVLM2 LoRA) | 그림 + 질문 → 글 (JSON) | `ml/vlm/` | `tools/vlm_server.py` (:8766) | 없음 (서버와 학습 코드만 남았다) |
| LLM (Ollama 관문) | 대화 → 글 | 학습 없음 | `tools/llm_server.py` (:8767) | 없음 |

- 근거: 엔진 노드는 `engine/nodes/{camera,mission,nav,status,vla}` 뿐이고 검출은 `object-detector/` 이며, 엔진 · viz · 시험 어디에도 `:8767` 이나 `/query` 를 부르는 코드가 없다.
- 기본 집기는 **정해진 동작** 이다 (`artifacts/srf_recycling_ws/configs/policy/mission/default.yaml` 의 `pick.vla.enabled: false`, `pick.planner.mode: script`). VLA 는 골라 쓰는 다른 길이고, 실패하면 정해진 동작으로 돌아간다 (`pick.vla.fallback: true`).
- 쓸 모델 이름은 `artifacts/srf_recycling_ws/configs/ml/model.json` 에 있다 (`{"detector": {"model": …}, "vla": {"model": "<run>/<step>"}}`) — viz 에서 고르면 노드가 이 파일을 고쳐 쓴다 (`engine/nodes/model_config.hpp`).

## 폴더

| 폴더 | 든 것 |
|---|---|
| `common/` | `devices.py` (cuda → gpu (mps·rocm·directml) → cpu 로 내려가기, onnxruntime provider), `smol.py` (SmolVLM2 불러오기와 만들기), `report.py` (학습의 `metrics.csv` · `report.html`) |
| `detector/` | `train.py` — 직접 짠 CenterNet 식 검출기. **종류 목록 `CLASSES` 의 정본** (YOLO 로 바꿀 때도 이것을 쓴다) |
| `yolo-obb/` | 돌아간 네모 YOLO (지금의 기본 검출기) — [README](yolo-obb/README_KO.md) |
| `yolo-seg/` | 윤곽 (다각형) YOLO — `convert.py` · `train.py` (끝나면 `artifacts/models/detector/yolo_seg_<이름>/` 에 바로 쓴다) |
| `vla/` | SmolVLA 집기 학습 (시범 → LeRobot → lerobot-train) + 옛 action head 코드 — [README](vla/README_KO.md) · [VLA.md](vla/VLA_KO.md) · [teacher.md](vla/teacher_KO.md) |
| `vlm/` | SmolVLM2 LoRA 학습 — [README](vlm/README_KO.md) · [VLM.md](vlm/VLM_KO.md) · [CUDA.md](vlm/CUDA_KO.md) |
| `llm/` | 문서만 — [README](llm/README_KO.md) |
| `*.sh` (이 폴더 바로 아래) | `make-vlm-data.sh` · `train-vlm.sh` · `make-vla-data.sh` · `train-vla.sh` · `train-pipeline.sh` · `stop-*.sh` — `vlm/` · `vla/` 안 스크립트의 **옛 사본**. 예를 들어 `ml/make-vla-data.sh` 는 기본이 `v3` 이고 `--pick-only` 가 없다. 새로 돌릴 때는 `ml/vla/*.sh` · `ml/vlm/*.sh` 를 쓴다 |

## 학습 데이터는 어디서 오나

`ml/` 은 시뮬레이터 코드를 링크하지 않고 **나온 파일만** 읽는다.

| 데이터 | 만드는 것 | 형식 | 쓰는 곳 |
|---|---|---|---|
| 검출 데이터 | `simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`) · data-maker 라벨러 (`data-maker/README.md`) | `<폴더>/{train,val,test}/labels.jsonl` + 그림 (물체 `bbox` · `polygon` · `visible_ratio` · 지도 마커 `bin_*` · `tag_*`) | `ml/detector` · `ml/yolo-*/convert.py` · `ml/vlm/vqa.py` |
| VLA 시범 | `simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`; 선생이 정답을 보고 집는다) | `episodes.jsonl` + `episodes/<번호>/{rgb,depth_aligned}/*`, `steps.jsonl` (10 Hz) | `ml/vla/to_lerobot.py` |

## 파이썬 환경 (venv 3 개)

| venv | 만드는 법 | 쓰는 곳 |
|---|---|---|
| `ml/.venv` | `./ml/setting-venv.sh [--cuda\|--cpu]` (+ YOLO 면 `./ml/yolo-obb/setup.sh` 로 ultralytics 를 더한다) | 검출기와 VLM 학습, `ml/vla/train.sh` (옛 head) |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` (uv, `lerobot[smolvla]==0.7.0`, torch 2.15.0 cu128) | SmolVLA 바꾸기와 학습, **VLA 서버** |
| `tools/.venv` | `./tools/setting-venv.sh [--cuda\|--cpu]` (CUDA 면 CUDA 12 용 onnxruntime-gpu 도 `tools/.ort-cuda12` 에) | 검출, VLM, LLM 서버 |

VLA 만 따로인 까닭: lerobot 이 torch 버전을 묶어 두어 다른 학습 코드와 환경을 같이 쓸 수 없다 (`ml/vla/setting-venv.sh` 의 주석).
AI API 서버 (`tools/cloude`) 는 표준 라이브러리만 쓴다 — `tools/.venv` 가 없으면 `python3` 로 돈다 (`tools/run-cloude.sh`).

## 서버 켜고 끄기

| 서버 | 포트 · 주요 길 | 켜기 / 끄기 | 로그 |
|---|---|---|---|
| 검출 | :8768 `POST /detect/<model>` | `./run-ai-servers.sh` (= `./run-detect-server.sh`) / `./stop-detect-server.sh` | `artifacts/logs/detect_server.log` |
| VLA | :8766 `POST /act/<run>/<step>` · `/load/<run>/<step>` | `./run-vla-server.sh [<run>/<step>]` / `./stop-vla-server.sh` | `artifacts/logs/vla_server.log` |
| AI API | :8769 `POST /<provider>/{llm,vlm,vla}` | `./tools/run-cloude.sh` / `./tools/stop-cloude.sh` (맨 위 폴더에는 없다) | `artifacts/logs/cloude_ai_server.log` · `cloude_usage.jsonl` |
| VLM | :8766 `POST /query` | `./run-vlm-server.sh` / `./stop-vlm-server.sh` | `artifacts/logs/vlm_server.log` |
| LLM | :8767 `POST /api/chat` | `./run-llm-server.sh` / `./stop-llm-server.sh` | `artifacts/logs/llm_server.log` |

- `./run-ai-servers.sh` 는 **검출 서버만** 켠다 (분리수거 미션이 늘 쓰는 것). `./stop-ai-servers.sh` 는 VLA → VLM → 검출 → LLM 을 끈다 (AI API 는 안 끈다).
- `./status-ai-servers.sh [llm] [detect] [vlm] [vla]` — 이름을 안 주면 검출만; 서버마다 `GET /health` 를 보여 준다.
- **VLM 과 VLA 는 둘 다 8766 을 써서** 한 PC 에서 같이 못 돈다. VLA 포트는 `SRF_RECYCLING_WS_VLA_PORT` 로 바꿀 수 있다.
- 켜는 스크립트는 `nohup` 으로 띄우고 PID 를 `artifacts/run/<이름>.pid` 에 적는다. 끄는 스크립트는 PID 파일을 쓰고, 없으면 그 포트에서 듣는 프로세스를 찾아 끈다.
- 같이 쓰는 환경 변수: `SRF_RECYCLING_WS_AI_BIND` (기본 `0.0.0.0` — 로봇이 LAN 으로 붙는다), `SRF_RECYCLING_WS_AI_DEVICE` (`auto|cuda|gpu|mps|cpu`), `SRF_RECYCLING_WS_AI_PYTHON`.
- 서버 로그 한 줄의 꼴 (`tools/server_log.py`): `time [server] REQUEST|RESPONSE|ERROR|EVENT {json}`; 그림의 base64 는 길이만 적는다.
- 다른 도구: `tools/gripper-mask/` — 손목 그림에서 그리퍼가 보이는 자리를 재서 검출이 무시할 가림 JSON 을 만든다 (`artifacts/srf_recycling_ws/configs/detector/{real,sim}_realsense_gripper_ignore_mask.json`) (차례는 `make_mask.py` 머리 주석에).

## 나온 것이 놓이는 곳

| 폴더 | 무엇 |
|---|---|
| `artifacts/datasets/…` | 학습 데이터 (검출 · VLA 시범 · LeRobot 으로 바꾼 것 · VLM 문답) |
| `artifacts/ml/<detector\|yolo-obb\|yolo-seg\|vla\|vlm>/runs/<이름>/` | 학습 결과 (체크포인트 · 그래프 · `test.txt` · ONNX) |
| `artifacts/models/detector/<이름>/` | **검출 서버가 읽는 모델**: `detector.onnx` + `classes.json` (`classes` · `width` · `height` · `format` · `description`) + `test.txt` |
| `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model/` | **VLA 서버가 읽는 모델** (`model.safetensors` 가 있는 것만 목록에 나온다) |
| `artifacts/models/vlm/<이름>/` | VLM 서버가 고를 수 있는 ONNX 폴더 (`decoder_model_merged.onnx` 가 있는 것) |
| `artifacts/ml/hf-cache` · `artifacts/ml/vlm/hf-cache` | Hugging Face 캐시 (VLA · VLM) |

모델 파일은 PC 서버만 읽는다. 로봇 (Pi) 에는 복사하지 않는다 — 답은 HTTP 로 온다.
**학습하기 전에 GPU 를 같이 쓰는 서버를 꺼야 한다** (`./stop-ai-servers.sh`).
