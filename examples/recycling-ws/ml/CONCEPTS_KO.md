[English](CONCEPTS.md) · 한국어

# 개념 — 로봇이 AI 를 쓰는 곳

## 0. 한 문장으로

**미션 코드 (규칙) 가 일을 차례로 하고, AI 는 "눈" (검출기) 과 골라 쓰는 "손" (VLA) 만 맡는다.**
경기장은 수거함 3 개 (캔 · 페트 · 종이) 가 있는 막힌 2.4×2.0 m 미로다. 로봇은 물품을 찾아 집어서 맞는 수거함에 넣는다.

```
손목 RealSense 그림 ──▶ object_detector (PC) ──POST /detect/<model>──▶ detect_server :8768 (YOLO-OBB)
                          │  물체 네모 + AprilTag → 깊이로 3D → 지도 마커
                          ▼
                    mission_manager (규칙: 보기 → 다가가기 → 집기 → 넣기)
                          │ 집는 방법 (정책 artifacts/srf_recycling_ws/configs/policy/mission/*.yaml)
                          ├─ script (기본)    : 손목 깊이 그림으로 잰 자리까지 IK
                          └─ vla              : vla_pilot ──POST /act/<run>/<step>──▶ vla_server :8766 (SmolVLA, 10 Hz)
                          (vla 가 못 쥐면 script 로)
```

## 1. 왜 이렇게 나누었나

- **자리는 숫자로 정확해야 한다.** 큰 언어 / 시각 모델이 글로 내는 네모는 몇 cm 에서 수십 cm 까지 틀린다. 그래서 "어디 있나" 는 네모를 내는 작고 빠른 **전용 검출기** 가 답하고, 3D 자리는 네모 안의 **깊이** 로 잰다.
- **차례는 규칙이 더 믿을 만하다.** 찾기 → 집기 → 넣기의 차례와 안전 (빠르기 · 관절 한계 · 시간 한도) 은 엔진의 미션 코드가 맡는다. 모델의 출력은 늘 "후보" 이고, 확인을 통과해야 로봇을 움직인다.
- **집기는 바꿔 끼울 수 있다.** 같은 자리에서 정책이 script 나 VLA 를 고르고, 실패하면 script 로 돌아간다 → 새 방법을 써 봐도 미션이 멈추지 않는다.
- **무거운 모델은 PC 에서 돈다.** 로봇 (Pi) 은 그림만 보내고, 물체는 PC 가 찾고 GPU 가 있는 서버가 답한다. 모델 파일은 로봇에 없다.

## 2. 모델마다 한 줄

| | 입력 | 출력 | 학습 | 문서 |
|---|---|---|---|---|
| 검출기 (기본 YOLO-OBB) | 그림 한 장 | `[{category, label, bbox 0~1000, angle, angle_confidence}]` + `tags` | 시뮬레이터와 진짜 사진의 라벨로 이어 배우기 | [yolo-obb/README.md](yolo-obb/README_KO.md) |
| VLA (SmolVLA) | 지시 + 손목 색 · 깊이 + 상태 값 9 개 | `[v, w, j1~4, grip, done]` 50 걸음 | 시뮬레이터 선생의 시범을 흉내 내기 | [vla/VLA.md](vla/VLA_KO.md) |
| AI API (Claude · OpenCode) | 손목 그림 + 상태 JSON | 쥐기 계획 JSON (bbox · 자세 · 관절 차례) | 없음 (프롬프트) | [tools/cloude/README.md](../tools/cloude/README_KO.md) — 지금 엔진은 부르지 않는다 |
| VLM · LLM | 그림 + 질문 / 대화 | 글 | VLM 만 LoRA | [vlm/VLM.md](vlm/VLM_KO.md) · [llm/README.md](llm/README_KO.md) — 지금 엔진은 부르지 않는다 |

## 3. 낱말

| 낱말 | 뜻 |
|---|---|
| 검출 (detect) | 그림에서 물체의 종류와 네모를 찾는 일. 네모 좌표는 그림 크기를 0~1000 으로 본 정수 `[x0, y0, x1, y1]` |
| OBB | 돌아간 네모. 누운 물품의 긴 축 각도를 준다 |
| AprilTag | 수거함 안쪽 뒷벽의 흑백 표시 (tag36h11, 30 = 캔 · 31 = 페트 · 32 = 종이). 수거함 종류를 확인하려고 검출 서버도 읽는다 |
| approach | 집을 물체 하나를 골라 그 앞에 서는 미션 단계 |
| VLA | Vision-Language-Action. 그림 + 지시 + 로봇 상태 → 바로 관절 명령 |
| 선생 (teacher) | 시뮬레이터의 정답을 보고 집는 스크립트. VLA 가 따라 할 동작을 만든다 → [vla/teacher.md](vla/teacher_KO.md) |
| 에피소드 (시범) | 선생이 한 번 집은 기록 (10 Hz 관측 + 동작) |
| 체크포인트 `<run>/<step>` | VLA 를 배우는 도중에 저장한 모델 (예: `smolvla-v11/020000`) |

## 4. VLA 는 강화학습이 아니다

**모방학습 (behavior cloning)** 이다. 보상도, 해 보며 배우는 고리도 없다. 선생이 만든 (관측, 동작) 짝을 그대로 따라 하도록 회귀한다.
"어긋났을 때 되돌아오는 법" 은 DART 로 넣는다: 시범을 녹화할 때 실제로 하는 동작에는 가끔 잡음을 넣고, 배울 정답은 선생의 깨끗한 동작으로 둔다.
시뮬레이터 데이터로만 배우므로 진짜 로봇과의 차이 (그림 · 물리 · 팔의 0 점) 는 남는다. 팔의 0 점은 다시 배우지 않고 `artifacts/srf_recycling_ws/configs/offset/real_vla_gripper_offset.json` 으로 맞춘다.

## 5. 학습 데이터는 시뮬레이터가 만든다

시뮬레이터는 학습 방법이 아니라 **데이터 공장** 이다: 그림과 정답을 함께 내놓는다.

| 공장 | 무엇 | 쓰는 곳 |
|---|---|---|
| `simulator/tools/dataset.cpp` · data-maker | 마구 섞은 장면의 그림 + 물체 네모 · 윤곽 · 보이는 비율 · 수거함 · 태그 | 검출기 (`ml/detector` · `ml/yolo-*`), VLM |
| `simulator/tools/vla_demos.cpp` | 선생이 집는 시범 (손목 색 · 깊이 · 관절 · 전류 · 동작) | VLA |

`ml/` 은 시뮬레이터 코드를 링크하지 않고 나온 파일만 읽는다. 진짜 사진은 data-maker 라벨러로 라벨을 붙여 검출 데이터에 섞는다 (그리퍼와 찌그러진 종이팩 종류는 진짜 사진의 라벨로만 배운다 — `ml/detector/train.py` 의 `CLASSES` 주석).

## 6. 기록

- 서버마다 묻고 답한 것을 `artifacts/logs/<server>_server.log` 에 적는다 (그림은 크기만). AI API 는 부를 때마다 `artifacts/logs/cloude_usage.jsonl` 에 한 줄을 적는다.
- 엔진 쪽: `object_detector/status` (검출 왕복 시간 · 마지막 답), `vla_pilot/status` (요청 수 · 평균 ms · 서버 `/health`) — viz 패널에서 볼 수 있다.
