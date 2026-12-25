[English](README.md) · 한국어

# ml/yolo-obb — 돌아간 네모 검출기 (지금의 기본 검출기)

**목표**: 손목 카메라 그림 한 장에서 캔 · 페트병 · 종이 · 상자 · 수거함 · AprilTag 를 찾고, **누운 물품은 어느 쪽으로 누웠는지** (긴 축의 각도) 까지 찾는다.
누운 병을 옆에서 쥐려면 방향을 알아야 한다 → 똑바른 네모가 아니라 돌아간 네모 (OBB) 를 내는 YOLO 를 쓴다.
처음부터 배우지 않고, 항공 사진 (DOTA) 으로 미리 배운 `yolo11s-obb` 를 우리 종류에 맞춰 이어 배운다.

## 종류 (17; 정본은 `ml/detector/train.py` 의 `CLASSES`)

`can/coca_cola_250ml` · `can/crushed_coca_cola_250ml` · `pet/monster_ball_soda_220ml` · `pet/monster_ball_soda_220ml_bare` ·
`paper/choco_emong_190ml` · `paper/matcha_emong_190ml` · `obstacle/cardboard_box` · `bin/can` · `bin/pet` · `bin/paper` ·
`tag/30` · `tag/31` · `tag/32` · `obstacle/gripper` · `paper/crushed_choco_emong_190ml` · `paper/crushed_matcha_emong_190ml` · `pet/crushed_monster_ball_soda_220ml`

차례를 바꾸면 안 된다 — 새 종류는 끝에 붙인다 (옛 모델의 번호가 그대로 맞게).

## 하는 법

```bash
./ml/yolo-obb/setup.sh     # ml/.venv 에 ultralytics · onnx · onnxslim (torch · numpy 버전은 그대로)
ml/.venv/bin/python ml/yolo-obb/convert.py --data artifacts/datasets/data-maker/sim_v3 --out artifacts/datasets/yolo-obb/sim_v3
ml/.venv/bin/python ml/yolo-obb/train.py --data artifacts/datasets/yolo-obb/sim_v3/data.yaml --name sim_v3
```

| 단계 | 하는 일 |
|---|---|
| `convert.py` | `{train,val,test}/labels.jsonl` → Ultralytics OBB 라벨 (종류 + 네 꼭짓점 0~1). 거르기 (보이는 비율 ≥ 0.3) 와 각도는 `ml/detector/train.py` 의 것을 쓴다. 선 물품, 수거함, 태그는 똑바른 네모, 누운 물품은 긴 축 θ 만큼 돌린 네모. 그림은 심볼릭 링크 |
| `train.py` | `--model yolo11s-obb.pt` · `--epochs 40` · `--imgsz 640` · `--batch -1` (GPU 메모리에 맞춘다) · `patience=10`. **좌우 뒤집기 끔** (`fliplr=0`: 뒤집으면 AprilTag 가 거울상이 되어 번호를 못 읽는다). 끝에 시험 mAP50 을 찍고 `best.onnx` 를 낸다 |

나오는 것: `artifacts/ml/yolo-obb/runs/<이름>/weights/{best.pt,best.onnx}`.

## 검출 서버에 넣기

`train.py` 는 서버 폴더를 만들지 않는다 (YOLO-seg 의 `train.py` 는 만든다). 손으로 놓는다:

```
artifacts/models/detector/<이름>/        (지금 쓰는 것: obb_40k — artifacts/srf_recycling_ws/configs/ml/model.json)
  detector.onnx    ← runs/<이름>/weights/best.onnx
  classes.json     {"classes": [위의 17 개], "width": 640, "height": 640, "format": "yolo-obb", "description": "…"}
  test.txt         (없어도 됨) key=value 줄 — /models 에 지표로 보인다
```

서버 (`tools/detector.py` 의 `_answer_obb`) 는 입력을 비율대로 줄여 회색 띠를 두르고 (letterbox), 점수 ≥ 0.4 만 남기고, 같은 종류가 겹치면 바깥 네모의 IoU 0.5 로 지운다 (돌아간 네모의 IoU 가 아니다). 답의 물체마다 `bbox` (돌아간 네모의 바깥 네모, 0~1000) · `angle` (긴 축, 그림의 x 축에서, + 가 아래쪽, −90~90°) · `angle_confidence` (길쭉할수록 1 에 가깝다) 가 있다.
