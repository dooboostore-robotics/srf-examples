[English](03-ai-responsibilities.md) · 한국어

# 03. AI 서버와의 경계

[차례](README_KO.md)

## 목표

신경망은 "그림 → 답" 만 하고, 그 답을 믿을지, 어떻게 쓸지는 우리 코드가 정한다. 그래서 모델을 바꿔도 미션 규칙과 안전 확인은 그대로이고, 서버가 죽어도 로봇이 엉뚱하게 움직이지 않는다.

| 서버 | 부르는 쪽 | 언제 | 돌려주는 것 | 우리 코드가 하는 일 |
|---|---|---|---|---|
| 검출 `tools/detect_server.py` (:8768) | `object_detector` (PC 프로그램) | 검출이 켜져 있거나 3 m 안의 shape 마커가 보이는 동안 매 프레임 | bbox · 종류 · 그림에서의 각도 · 윤곽 · AprilTag | 거르기, 깊이로 3D, 이어 보기와 지도 마커 |
| VLA `tools/vla_server.py` (:8766) | `vla_pilot` | `pick.vla.enabled` 일 때 집는 동안 | 50 걸음 동작 `[v, w, j1~4, grip, done]` | 한계로 자르고 10 Hz 로 실행, 2 걸음마다 다시 묻는다 |
| AI 계획 `tools/cloude/cloude_ai_server.py` (:8769) | 지금 엔진에는 없다 | 손으로 (curl) | 물체 네모 · 섬 / 누움 · 몸을 조금 옮기기 · 관절 차례 | — |

## 검출 서버 → 물체 마커

### 보내고 받는 것

- 검출이 켜지면 (`object_detector/set_watch` · `watch`) `object_detector` 는 손목 RealSense 의 색 프레임을 **한꺼번에 12 장까지** 보낸다 — WiFi 왕복이 길어서 한 장씩 보내면 1 초에 3–5 장밖에 안 됐다 (`object-detector/object_detector_node.hpp`).
- 요청: `POST <server>/detect/<model>` multipart — `info` (인코딩 · 폭 · 높이 · `meta`: 찍은 때와 그때의 TF `base_link←camera`, `map←base_link`, `base_link←end_effector_link`) + 그림 바이트 (`object-detector/object_detector_node.cpp`). 서버에는 기본 모델이 없다 — 모델 이름은 `model.json detector.model` (지금 `obb_40k`) 에서 오거나 viz 에서 고른다 (`object_detector/model`).
- 답: `objects: [{category, label, bbox(0~1000), angle?, angle_confidence?, polygon?, score…}]`, `tags`. 종류는 `can | pet | paper | bin | tag | obstacle` (`perception.hpp`). YOLO-OBB 모델은 돌아간 네모의 긴 축을 `angle` 로 준다 (`tools/detector.py`). 서버가 준 칸은 모두 `seen` 에 실린다.

### 거르는 것 (`object-detector/object_detector_node.cpp`)

1. **그리퍼 가림** — 손목 카메라에 보이는 로봇 자신의 그리퍼. 지금 벌린 정도에 가장 가까운, 재어 둔 다각형 (`artifacts/srf_recycling_ws/configs/detector/<real|sim>_realsense_gripper_ignore_mask.json`) 이 네모 (윤곽이 있으면 윤곽) 의 60 % 넘게 덮으면 그 검출을 버린다 (`gripper_mask.hpp`, `detect_ignore.hpp`).
2. **종류마다 거르기** — `artifacts/srf_recycling_ws/configs/detector/<real|sim>_realsense_ignore.json`: 너무 작거나 큰 네모, 꺼 둔 종류 (`detect_ignore.hpp`).
3. **자기 팔** — 팔 링크를 TF 로 그림에 비춘다. 그 선이 상자 (box) 네모에 점 2 개 넘게 들어가면 그 상자 검출을 버린다 (물품은 남긴다. 팔이 물품으로 뻗는 중이니까).
4. 마커로 올리기 전에 빼는 것: 로봇 몸 위의 것 · 손끝에서 10 cm 안의 물품 · 상자에서 20 cm 안의 물품 (상자 모서리를 물품으로 잘못 본 것) · 지도 벽 안이거나 칸에서 25 cm 넘게 벗어난 것 · **수거함 구역 안의 물품** (이미 넣은 것). 깊이로 잰 크기가 16 cm 를 넘으면 물품이 아니라 상자로 본다.

`bin` 과 `tag` 검출은 마커로 만들지 않는다. 수거함은 지도 마커로만 안다.

### 깊이로 자리 재기 (`perception.hpp`)

`locate_shape(frame, bbox, radius)` — bbox 안의 깊이에서 **바닥 위로 솟은 덩어리** 를 골라 가운데 (base_link), 바닥에서 본 긴 축 방향 (`axis_yaw`), 길쭉한 정도 (`elongation`), 바닥 넓이를 돌려준다. 색 프레임과 깊이 프레임은 시각이 가장 가까운 것끼리 짝짓고, 깊이 센서 (왼쪽 IR) 의 자세를 따로 쓴다. 물품은 보이는 면에서 가운데까지 반지름 3.3 cm 를 더한다 (`object-detector/object_detector_node.cpp`).

- 섬 / 누움: 덩어리 꼭대기가 8 cm 보다 높으면 `standing`, 아니면 `lying` (`object-detector/object_detector_node.cpp`).
- 누운 물체의 긴 축: 덩어리가 길쭉하면 (1.6 이상) 그 축; 아니면 검출 각도 (`angle_confidence ≥ 0.5`) 를 물체 높이의 바닥에 비춘 것.

### 지도 마커 두 가지

**shape 마커 `shape_<번호>` 가 분리수거 미션이 고르는 것이다.** 깊이만으로 나온다: `point_cloud_reconstruction` (역시 PC 프로그램 안) 이 바닥에 놓인 것을 찾고, `object_detector` 가 물체마다 계속 가는 번호를 붙여 `pose` · `height` · `seen` · `views` 와 함께 지도에 올린다. 마지막으로 고친 지 3 s 가 지나면 사라진다. shape 마커 가까이의 검출은 표로 세고, 가장 많은 표를 받은 종류를 `class` 로 적는다 — 미션은 `class` 가 아직 찾는 종류인 마커만 집는다.

**이어 본 것 `item_*` · `box_*`** 는 검출 서버에서 온다 (`object_marks.hpp`):

- 같은 물체: 15 cm (물품) 나 25 cm (상자) 안에서 다시 보이면 자리를 평균낸다. 물품은 종류가 달라도 같은 물체로 보고, 가장 자주 나온 종류를 쓴다 (캔 / 페트를 헷갈리는 일).
- 상태: `tentative` (후보) → 처음 10 프레임 안에 두 번 보이면 `confirmed` → 지금 프레임에 없으면 `coasting`.
- 빼기: 보여야 할 자리 (화면 안, 거리 안, 그리퍼에 안 가림) 가 깊이로 3 프레임이면서 0.7 s 넘게 바닥뿐일 때, 깊이를 못 쓰면 1.5 s 동안 한 번도 안 보일 때. 10 프레임 안에 확정되지 않은 후보는 헛것으로 보고 뺀다.
- 마커 이름 `item_<종류>_<번호>` · `box_<번호>`, 속성 `category` · `seen` · `track` · `state` · `confidence` · `pose` · `length`. 이름 붙여 기억한 마커 `memory_<이름>` 은 저절로 빼지 않는다 (`object_detector/remember` · `forget`).

## VLA 서버 ↔ vla_pilot

**언제 쓰나**: `pick.vla.enabled` 가 켜져 있을 때, **쥐는 순간에만**. 그 앞의 스킬 (다가가기, 가까이 다가가기) 이 팔이 물체에 닿는 자리까지 로봇을 데려가고, 그때 VLA 가 넘겨받는다 (`skills/pick.cpp`). 처음부터 맡겼더니 빈 바닥이나 허공을 쥐었다.

미션 → `vla_pilot` (액션 `vla_pick`, `skills/pick.cpp`):

```json
{"task": "pick up the can", "url": "<model.json vla.url or pick.vla.url>",
 "target": [x, y, z], "execute_steps": 2, "hz": 10, "timeout_s": 40}
```

- `task` 의 말: can → `can`, pet → `plastic bottle`, paper → `paper box`.
- `target` 은 지도 마커가 아니라 **방금 깊이 그림으로 잰 물체 가운데 (base_link)** 다.
- 팔은 먼저 주행 자세 (cruise) 로 두고 그리퍼를 연다.

`vla_pilot` → VLA 서버 (`vla_pilot_node.cpp`):

- 요청 `POST <server>/act/<model.json vla.model>` multipart: `info {task, state, realsense{encoding,width,height}, depth{…}}` + RealSense 색 그림 + 깊이 그림.
- `state` 는 값 9 개: 관절 4 (관절 보정을 뺀 것) · 그리퍼 위치 · 그리퍼 전류 · 목표 xyz.
- 답 `{"actions": [[v, w, j1, j2, j3, j4, grip, done], …]}` (50 걸음 = 10 Hz 로 5 s).
- 실행: 10 Hz 로 한 걸음씩. `v` 는 0.15 m/s, `w` 는 1.0 rad/s 까지로 잘라 `cmd_vel_recycle` 로 보내고, 관절에는 보정을 더해 한계로 자르고, 그리퍼는 −10 ~ 17.5 mm 로 잘라, 둘 다 `arm_joint_command_mission` 으로 보낸다 (`vla_pilot_node.cpp`).
- **다시 묻는 간격**: 묶음에서 `execute_steps` (지금 2) 걸음을 쓰면 지금 본 것으로 다시 묻는다. 기다리는 동안 남은 걸음을 계속하고, 새 묶음이 오면 본 때부터 지난 만큼 걸음을 건너뛰어 갈아탄다. 5 걸음으로 했더니 너무 늦게 다시 봐서, 내려가서 안 닫고 도로 올라와 허공에서 닫았다 (`mission_policy.hpp`).
- 끝: 동작 `done > 0.5` → ok, 40 s 넘음 → timeout, 서버 연속 3 번 실패 → server, 3 s 동안 그림 없음 → camera, 취소 → cancel.

미션 쪽 판정: VLA 가 도는 동안 0.5 s 마다 그리퍼가 쥐었는지 보고, **연달아 2 번 쥐었으면 VLA 를 끊고** 그리퍼를 닫은 채 손을 든다. VLA 가 `done` 이라고 해도 쥔 것이 확인되어야 성공이다. 3 번 (`pick.vla.attempts`) 못 쥐고 `fallback` 이 켜져 있으면 정해진 동작으로 집는다. 스킬 `pick_vla` 는 VLA 만 한다: fallback 이 없다.

관절 보정: `artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json` 의 `vla_joint_offset_rad` — 학습한 (시뮬) 팔과 진짜 팔의 0 점 차이. 집을 때마다 다시 읽는다. 진짜 로봇의 값은 지금 0 이다.

## AI 계획 서버 (Claude · OpenCode)

**지금 엔진은 부르지 않는다.** 이 서버에 쥘 점을 묻던 옛 집기 코드는 없어졌다. `pick.planner.mode = claude` 와 `pick.planner.url` 은 아직 읽어서 보여 주지만 (`recycle/policies`, `vla_pilot/status`), 집기는 모두 정해진 동작 아니면 VLA 다. 서버는 손으로 써 보려고 남겨 두었다: [tools/cloude/README.md](../../tools/cloude/README_KO.md).

## LLM · VLM

`run-llm-server.sh` · `run-vlm-server.sh` 와 `tools/llm_server.py` · `tools/vlm_server.py` 는 있지만, **지금의 미션, 검출, 주행, VLA 노드에는 LLM 이나 VLM 서버를 부르는 코드가 없다**. 명령 문장은 규칙으로 읽고 (낱말 맞추기, `parse_command`), 목표를 고르고 미루는 것은 VLM 이 아니라 shape 마커와 미션 규칙이 한다. (AI 계획 서버에도 `/llm` · `/vlm` 길이 있지만 엔진은 그 어느 길도 부르지 않는다.)

[이전: 명령 하나의 처음부터 끝까지](02-command-lifecycle_KO.md) · [다음: 분리수거 미션](04-sorting-mission_KO.md)
