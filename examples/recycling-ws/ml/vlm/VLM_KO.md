[English](VLM.md) · 한국어

# VLM — 그림 + 질문 → 글 (JSON)

**목표**: 사진 한 장과 영어 질문을 받아 "무엇이 어디에 보이나" 를 JSON 글로 답하는 작은 시각-언어 모델.
처음부터 만들지 않고, 작은 공개 모델 (SmolVLM2-500M) 을 시뮬레이터가 저절로 만든 정답으로 가볍게 이어 배워 (LoRA) 우리 물품을 알아보게 한다.

## 0. 지금 상태

- **엔진은 VLM 을 부르지 않는다.** 엔진 노드는 `engine/nodes/{camera,mission,nav,status,vla}` 이고 `/query` 를 부르는 코드가 없다.
- 물체 찾기는 **검출기** 가 한다 (`ml/yolo-obb`, `tools/detect_server.py`). 까닭: VLM 이 글로 내는 bbox 는 IoU 가 낮아 자리로 쓰기 어렵고 (`ml/detector/train.py` 의 주석: IoU 2~6 %), 검출기는 CPU 에서도 돌 만큼 작고 빠르다.
- 그래서 이 폴더는 "그림 + 글" 질문이 다시 필요할 때를 위해 남겨 둔 학습 · 서버 코드다. 큰 상용 모델에 그림을 묻는 길은 따로 있다: `tools/cloude` 의 `POST /<provider>/vlm`.

## 1. 배우는 법

| 항목 | 값 (근거) |
|---|---|
| 바탕 | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` (`ml/common/smol.py BASE_MODEL`) |
| 배우는 곳 | 언어 모델의 q/k/v/o · gate/up/down 에 LoRA (rank 16, alpha 32, dropout 0.05). 시각 인코더는 얼린다 (`train.py`) |
| 손실 | 답 토큰만 — 질문 쪽은 `-100` 으로 가린다 |
| 보고서 | `<out>/metrics.csv` 에 이어 쓰고, `<out>/report.html` 을 계속 다시 쓴다 (`ml/common/report.py`) |
| 이어 하기 | `--resume auto`: 가장 새 체크포인트 · 마지막으로 끝낸 에폭의 다음부터 |

## 2. 데이터와 과제

`simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`) 가 장면, 로봇 자세, 카메라, 조명을 마구 섞어 그리고 정답을 붙인다 (`labels.jsonl`: 물체 bbox · 윤곽 · 보이는 비율 · 지도 마커 네모).
`vqa.py` 가 이것을 질문과 답으로 바꾼다.

| 과제 | 질문 | 답 |
|---|---|---|
| **detect** | `Map markers in view: …` 줄 + `List every object you can see on the work mat in JSON.` | `[{"category","label","bbox":[x0,y0,x1,y1]}]` (왼쪽부터, 정수 0~1000) |
| step | 라벨에 `steps` 가 있을 때만 | 지금의 `dataset.cpp` 는 `steps` 를 쓰지 않는다 → **detect 과제만 나온다** (`vqa.py` 가 경고를 찍는다) |

- 보이는 비율이 0.3 보다 작은 물체는 "보이는" 것으로 치지 않는다 (`MIN_RATIO`).
- 문맥 줄 `Map markers in view:` 는 40 % 를 `none` 으로 바꾼다 — 지도가 없어도 물체를 보게.
- bbox 가 정수 0~1000 인 까닭: 해상도와 상관없이 같은 토큰이 되게.

## 3. 서버 — `tools/vlm_server.py` (:8766, `tools/.venv`)

| 길 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "model": 이름표, "name", "models": [고를 수 있는 ONNX 폴더]}` |
| `GET /models` · `GET /` | 목록 JSON · 고르는 페이지 |
| `POST /query` | `{"image_b64", "encoding": jpeg\|png\|rgb8\|bgr8, "width", "height", "question"}` → `{"ok", "answer"}` |
| `POST /model` | `{"name"}` → `artifacts/models/vlm/<이름>` 의 ONNX 로 바꾼다 |

- 질문에 `List every object you can see` 가 있으면 VLM 대신 **검출기** 가 답한다 (`artifacts/models/detector/` 에서 가장 새 폴더; `SRF_RECYCLING_WS_DETECTOR=0` 으로 끄고, `SRF_RECYCLING_WS_DETECTOR_DIR` 로 정한다).
- 켜기: `./run-vlm-server.sh`. 모델을 고르는 차례 (`tools/run-vlm.sh`): `SRF_RECYCLING_WS_VLM_ONNX` → `SRF_RECYCLING_WS_VLM_NAME` (= `artifacts/models/vlm/<이름>`) → `artifacts/models/vlm/` 의 가장 새 ONNX 폴더 → `artifacts/ml/vlm/runs/v3/onnx` → torch `artifacts/ml/vlm/runs/v3/merged` (`SRF_RECYCLING_WS_VLM_MODEL`).
- VLA 서버와 같은 8766 을 쓴다 — 한 PC 에서 같이 못 돈다.

## 4. 한계

- 시뮬레이터 그림으로만 배웠다. 진짜 사진의 평가 묶음이 없다.
- 글로 나온 bbox 는 자리로 믿기 어렵다 (0 절).
- step 과제를 만들던 데이터 길 (`ai::step_prompt` · `ai::rule_steps`, `data-maker/make-vlm-data.sh` 의 `srf_recycling_ws_real_steps`) 은 이제 빌드에 없다.
