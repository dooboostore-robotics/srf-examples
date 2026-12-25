[English](README.md) · 한국어

# ml/vla — SmolVLA 집기 학습

**목표**: 로봇이 물체 앞에 서면, 정책 (VLA) 이 손목 그림과 팔 상태만 보고 팔과 그리퍼를 움직여 집는다.
개념, 입출력, 한계는 **[VLA.md](VLA_KO.md)** 에, 따라 할 동작을 만드는 선생은 **[teacher.md](teacher_KO.md)** 에 있다. 이 쪽은 파일과 돌리는 법만 다룬다.

## 지금의 길 (SmolVLA)

```bash
./ml/vla/setting-venv.sh                                   # ml/vla/.venv (uv, lerobot[smolvla] 0.7.0 · torch 2.15.0 cu128)
./build.sh simulator                                       # 시범 만드는 것 srf_recycling_ws_vla_demos
./ml/vla/teacher-eval.sh                                   # (골라서) 선생 시험: 그림 없이 2400 번 → 구간별 성공 표
VERSION=v11 VLA_EPISODES=1000 ./ml/vla/make-data.sh       # 시범 → artifacts/datasets/vla/v11 (--pick-only, 모든 코어)
VERSION=v11 STEPS=20000 BATCH=16 ./ml/vla/train-smolvla.sh # LeRobot 으로 바꾸기 → lerobot-train (CUDA, tmux 권장)
./run-vla-server.sh smolvla-v11/020000                    # :8766 서버, 이 체크포인트를 미리 올린다
```

| 파일 | 하는 일 |
|---|---|
| `make-data.sh` | 시범 만들기를 나눠 나란히 돌린다 → `episodes.jsonl` + `episodes/<번호>/` 로 합친다. 환경 변수 `VERSION` (v11) · `VLA_EPISODES` (200) · `VLA_DATA_JOBS` (코어 수) · `VLA_PICK_ONLY` (1) · `VLA_TEACHER` · `FORCE` |
| `to_lerobot.py` | 시범 → LeRobot 데이터셋. **성공한 에피소드만**. `--format pick` (기본) · `v10` (옛 형식). 목표 xyz 에 잡음 (에피소드마다 치우침 σ 2 cm + 걸음마다 σ 5 mm). 깊이는 가까울수록 밝은 3 채널이 된다 (2 m 이상이거나 값이 없으면 0) |
| `train-smolvla.sh` | `to_lerobot.py` (없을 때만) → `lerobot-train --policy.path=lerobot/smolvla_base`, 카메라 이름을 `camera1·2(·3)` 로 바꾸고 2000 step 마다 저장. 나오는 곳 `artifacts/ml/vla/runs/smolvla-<VERSION>/checkpoints/<step>/pretrained_model` |
| `teacher-eval.sh` · `teacher_report.py` | `vla_demos --pick-only --eval` (그리지 않아 빠르다) 을 돌려 선생의 성공을 거리 · 옆 각도 · 누움 · 벽까지 거리 · 종류로 나눠 표로 낸다 (`artifacts/datasets/vla/teacher-eval/report.md`) |
| `teacher.json` | 선생의 값 (`vla_demos` 가 읽는다) — [teacher.md](teacher_KO.md) |
| `setting-venv.sh` | VLA 만의 venv. 서버 `tools/vla_server.py` 도 이 venv 에서 돈다 |
| `stop.sh` | 도는 시범 만들기와 학습을 끈다 (`ml/stop-vla.sh`) |

시범을 손으로 만들려면: `$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out DIR --episodes 20 --seed 1 [--pick-only] [--dart 0.5] [--camera 640x360] [--max-steps 350] [--teacher ml/vla/teacher.json] [--view] [--eval]`.

## 옛 action head 코드 (지금 데이터로는 안 돈다)

`data.py` · `features.py` · `train.py` · `evaluate.py` · `export_onnx.py` · `train.sh` 는 "얼린 SmolVLM2 특징 + 작은 MLP head" 모델을 배우던 것이다 (`ml/.venv` 를 쓴다).
`data.py` 는 `state.target_xyz` · `state.bin_xyz` · `action.buzzer` 를 읽는데, 지금의 `vla_demos` 는 목표 자리를 `truth.target_xyz` 에만 적고 수거함과 버저 값은 적지 않는다 → 지금 시범으로 돌리면 없는 키에서 멈춘다.
이 head 의 ONNX 를 읽는 서버나 엔진 노드도 없다 (`tools/vla_server.py` 는 SmolVLA 체크포인트만 올린다).
