[English](VLA.md) · 한국어

# VLA — 손목 그림 + 팔 상태 → 집는 팔 동작

**목표**: 물체 앞에 선 로봇이 "pick up the can" 같은 한 줄 지시와 손목 RealSense 그림만 받고, 0.1 s 마다 팔 관절과 그리퍼를 어떻게 움직일지 스스로 정한다.
정해진 동작의 집기는 "물체가 여기 있다" 는 3D 어림 하나를 믿고 한 번에 움직인다. 그 어림이 몇 cm 틀리면 놓친다.
VLA 는 움직이면서 그림을 계속 다시 보고 고치므로, 자리 어림이 조금 틀려도 따라잡을 수 있다 — 그래서 둔다.

빗대면: 정해진 동작은 "눈 감고 외운 자리로 손 뻗기", VLA 는 "보면서 손을 고치기" 다.

## 1. 모델 — SmolVLA (Hugging Face LeRobot)

- 미리 배운 `lerobot/smolvla_base` 를 우리 시범으로 **이어 배운다** (`ml/vla/train-smolvla.sh`).
- **모방학습** 이다. 보상도 RL 도 없고, 시뮬레이터의 선생이 한 것을 따라 배운다 → [teacher.md](teacher_KO.md).
- 한 번 물으면 **50 걸음 (10 Hz 로 5 s)** 의 동작 묶음을 준다 (`engine/nodes/vla/vla_pilot_node.hpp`).

## 2. 입력과 출력 — 두 형식

모델 입력의 차례와 크기는 `ml/vla/to_lerobot.py` 의 `FORMATS` 한 곳에서 정한다. 서버도 이 표를 가져다 쓴다 (학습과 추론이 어긋나지 않게).

| 형식 | 카메라 | state | action |
|---|---|---|---|
| **pick** (지금, `--pick-only` 시범) | `realsense` 손목 색 640×360 · `depth` 색에 맞춘 깊이 640×360 | **9**: j1~j4 · grip (그리퍼 위치) · cur_grip (그리퍼 전류) · target_x·y·z (목표 가운데, base_link, m) | **6**: j1~j4 · grip · done |
| v10 (옛 형식, `smolvla-v10`) | realsense 640×360 · pi 400×300 · depth 424×240 | 13: 관절 5 · 전류 5 · odom v·w · 앞쪽 라이다 최솟값 | 8: v · w · j1~j4 · grip · done |

- **그리퍼 전류** 를 넣는 까닭: 쥐었는지는 그림보다 전류가 더 확실하다 (선생도 닫기의 끝을 전류 ≥ 0.5 A + grip 으로 정한다).
- **목표 xyz** 를 넣는 까닭: 같은 종류가 여럿 보일 때 "어느 것" 인지 알려 준다. 진짜 로봇에서는 검출 / 이어 보기에서 오는 틀릴 수 있는 값이라, 학습할 때 일부러 잡음을 넣는다 (에피소드마다 치우침 σ 2 cm + 걸음마다 σ 5 mm).
- **depth** 는 3 채널 그림으로 넣는다: 가까울수록 밝고, 2 m 이상이거나 값이 없으면 0 (`DEPTH_FAR_MM = 2000`).
- 지시는 `pick up the <종류의 말>` (can · aluminum can · drink can · PET bottle · plastic bottle · paper · paper box · carton 중 하나; `vla_demos.cpp category_word`).
- **done**: 선생이 끝났다고 한 걸음에서 1. 엔진은 0.5 를 넘으면 집기를 끝낸다.

## 3. 서버 — `tools/vla_server.py` (:8766, `ml/vla/.venv`)

| 길 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "models": ["<run>/<step>" …], "loaded": [{"name","format","state"}], "name", "loading", "error"}` |
| `POST /load/<run>/<step>` | 뒤에서 올리기 시작한다 (바로 답한다) — 엔진이 model.json 의 모델을 미리 올린다 |
| `POST /act/<run>/<step>` | multipart: `info` JSON `{"task", "state": [...], "realsense": {"encoding": jpeg\|rgb8\|bgr8, "width", "height"}, "depth": {"encoding": 16UC1\|jpeg, …}}` + 그림 부분 `realsense` · `depth` (v10 은 `pi` 도) → `{"actions": [[v, w, j1, j2, j3, j4, grip, done] × 50], "ms"}`. 아직 안 올라왔으면 503 |

- 모델 형식은 체크포인트의 **action 길이** 로 안다 (6 = pick, 8 = v10). state 수가 형식과 다르면 400.
- 답은 **늘 값 8 개** 다. pick 형식이면 앞에 v, w = 0 을 붙인다 (몸은 서 있다) — 그래서 엔진은 한 형식만 읽으면 된다.
- 체크포인트 목록: `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model/model.safetensors` 가 있는 것. GPU 에는 2 개까지 두고, 가장 오래 안 쓴 것부터 내린다.
- `--dump DIR` 이면 요청마다 그림, state, 동작을 `.npz` 로 남긴다 (학습 프레임과 견주려고).

## 4. 엔진 안에서 — `vla_pilot` 노드 (액션 `vla_pick`)

1. `mission_manager` 가 팔이 물체에 닿는 자리까지 가서 깊이 그림으로 가운데를 재고 `vla_pick` 을 부른다 (정책 `pick.vla.enabled` 또는 스킬 `pick_vla`).
2. 노드가 가장 새 손목 색 · 깊이 · joint_states 로 state 값 9 개를 만들어 `POST <server>/act/<model.json 의 vla>` 를 한다.
3. 받은 50 걸음을 10 Hz 로 하고, `execute_steps` 걸음 (기본 2) 뒤에 다시 묻는다. 기다리는 동안 남은 걸음을 계속해서 움직임이 멈추지 않는다.
4. 관절은 한계로 자르고, `artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json` 의 `vla_joint_offset_rad` 를 보낼 때 더하고 state 에서 뺀다 — 다시 배우지 않고 시뮬 팔과 진짜 팔의 0 점 차이를 맞춘다.
5. done, 시간 초과 (40 s), 서버 오류에서 끝난다; `pick.vla.attempts` (3) 번 못 쥐면 정해진 동작으로 돌아간다 (`pick.vla.fallback`).

서버 주소는 정책 `pick.vla.url` (기본 `http://pa200.local:8766/act`; `vla-local.yaml` 은 `127.0.0.1`). 모델은 viz 의 VLA 패널에서 고르고 `artifacts/srf_recycling_ws/configs/ml/model.json` 의 `vla.model` 에 적힌다.

## 5. 알려진 한계

- 시범은 **시뮬레이터에서만** 온다. 진짜 로봇의 시범 데이터가 없다 — 그림과 물리의 차이는 보정과 잡음으로만 메운다.
- 시범의 목표는 팔이 닿는 곳에서 뽑는다 (어깨에서 0.10~0.50 m, 옆으로 ±90°). 그 밖은 본 적 없는 상황이다.
- 선생이 실패한 에피소드는 학습에서 뺀다. 선생이 자주 실패하는 구간 (`teacher-eval.sh` 표에 `!`) 은 시범이 적다.
- `vla_pilot` 은 pick 형식의 state 9 개를 보낸다. v10 형식 체크포인트 (state 13 개) 면 서버가 400 을 준다: pick 형식을 골라야 한다.
