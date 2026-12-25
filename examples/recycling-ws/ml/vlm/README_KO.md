[English](README.md) · 한국어

# ml/vlm — SmolVLM2 LoRA 이어 배우기

개념, 서버, 한계는 **[VLM.md](VLM_KO.md)** 에, NVIDIA GPU 에서 배우는 법은 [CUDA.md](CUDA_KO.md) 에 있다. 이 쪽은 파일과 돌리는 법만 다룬다.
**지금 엔진은 VLM 을 부르지 않는다** (물체 찾기는 검출기 `ml/yolo-obb` 가 한다). 학습 코드와 서버 (`tools/vlm_server.py`) 는 남아 있다.

| 파일 | 하는 일 |
|---|---|
| `make-data.sh` | 시뮬레이터 `srf_recycling_ws_dataset` 으로 train/val/test 그림 + `labels.jsonl` 을 만들고 `vqa.py` 로 문답 jsonl 로 바꾼다 |
| `vqa.py` | `labels.jsonl` → 한 줄에 `{"image", "task", "question", "answer", "expect", "context"}` 하나 (detect 과제, 라벨에 `steps` 가 있으면 step 과제도) |
| `train.py` | LoRA 학습 (바탕은 `ml/common/smol.py` 의 `HuggingFaceTB/SmolVLM2-500M-Video-Instruct`). 체크포인트 · 이어 하기 · `metrics.csv` · `report.html`; 끝에 `<out>/merged` |
| `merge.py` | `<run>/adapter` 를 바탕에 합쳐 `<run>/merged` 를 다시 만든다 |
| `evaluate.py` | 시험 묶음을 채점한다 (IoU≥0.5 의 검출 정밀도 / 재현율, step 이 있으면 첫 step 정확도). torch `--model` 또는 ONNX `--onnx` |
| `export_onnx.py` | `vision_encoder.onnx` · `embed_tokens.onnx` · `decoder_model_merged.onnx` + processor (공식 SmolVLM2 ONNX 와 같은 이름); `--check IMAGE` 는 torch 의 답과 견준다 |
| `train.sh` | 데이터 (없으면) → 학습 → 시험 → ONNX 를 차례로. 환경 변수는 `--help` |
| `train-cuda.sh` | 다른 (CUDA) PC 로 옮긴 데이터로 학습만 한다 ([CUDA.md](CUDA_KO.md)) |
| `test_vqa.py` | `vqa.py` 의 시험 |
| `smol.py` · `report.py` | `ml/common/` 의 것을 불러오는 얇은 파일 |
| `stop.sh` | 학습과 데이터 만들기를 끈다 (`ml/stop-vlm.sh`) |

```bash
./ml/setting-venv.sh                       # ml/.venv
VERSION=v3 ./ml/vlm/train.sh               # artifacts/datasets/vlm/v3 → artifacts/ml/vlm/runs/v3/{merged,onnx,test.txt,report.html}
```

주요 환경 변수 (`train.sh`): `VERSION` (v3) · `VLM_EPOCHS` (4) · `VLM_BATCH` (6) · `VLM_ACCUM` (1) · `VLM_RANK` (16) · `VLM_TRAIN_COUNT` (4000) · `VLM_VAL_COUNT` · `VLM_TEST_COUNT` (300) · `VLM_DEVICE` (auto) · `VLM_BASE_MODEL` · `FORCE` (데이터 다시 만들기).

한 단계씩:

```bash
P=ml/.venv/bin/python; D=artifacts/datasets/vlm/v3; R=artifacts/ml/vlm/runs/v3
$P ml/vlm/vqa.py $D/train --out $D/train.jsonl --seed 1
$P ml/vlm/train.py --data $D/train.jsonl --val $D/val.jsonl --out $R --epochs 4
$P ml/vlm/evaluate.py --data $D/test.jsonl --model $R/merged --records $R/test.jsonl
$P ml/vlm/export_onnx.py --model $R/merged --out $R/onnx
```

서버에서 고를 수 있게 하려면 ONNX 폴더를 `artifacts/models/vlm/<이름>/` 에 둔다 (심볼릭 링크도 된다) → [VLM.md](VLM_KO.md) 3 절.
