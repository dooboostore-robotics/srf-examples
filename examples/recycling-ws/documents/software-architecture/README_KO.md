[English](README.md) · 한국어

# 분리수거 소프트웨어 구조

> 범위: `recycling-ws` 의 미션, 검출, 주행, VLA 노드가 어떻게 같이 일하나. 엔진의 바탕 (하드웨어, 센서, SRF 프레임워크) 은 [../engine.md](../engine_KO.md) 를 본다.
> 여기 적힌 것은 모두 지금 소스 코드를 따른다. 미션 규칙의 요약은 [../mission.md](../mission_KO.md) 에 있다.

## 큰 그림

```mermaid
flowchart LR
  UI[viz 웹<br/>분리수거 탭 · 미션 패널] -->|RPC recycle/start| WEB[viz-web 서버]
  WEB -->|액션 recycle| M[mission_manager]
  UI -->|서비스 recycle/stop · skills/stop| M
  M -->|서비스 object_detector/set_watch| D[object_detector<br/>PC 에서 따로 도는 프로그램]
  D -->|HTTP POST /detect/model| DS[(검출 서버<br/>tools/detect_server.py :8768)]
  D -->|토픽 object_detector/seen · shapes| M
  D -->|서비스 map_marker/upsert · remove| MK[map_marker]
  MK -->|토픽 map_markers| M
  M -->|액션 navigate_through_poses| NAV[bt_navigator / Nav2]
  M -->|액션 move_action| MV[MoveIt move_group]
  M -->|액션 vla_pick| V[vla_pilot]
  V -->|HTTP POST /act/model| VS[(VLA 서버<br/>tools/vla_server.py :8766)]
  M -->|토픽 recycle/status · skills/status| UI
```

### "분리수거해" 명령 하나

1. viz 가 RPC `recycle/start {text}` 를 부르고, viz-web 서버가 액션 `recycle` 에 goal 을 보낸다 (`viz/web/main.cpp`).
2. `mission_manager` 가 문장을 스킬 `recycle` 로 바꾸고, 다른 스킬이 팔 · 바퀴 · 그리퍼를 쓰고 있지 않은지 본다 (`engine/nodes/mission/mission_manager_node.cpp`).
3. 정책 YAML, 팔 자세, 그리퍼 겨냥 보정을 다시 읽는다 (`mission_manager_node.cpp`).
4. 검출을 켜고 (`object_detector/set_watch`), 제자리에서 한 바퀴 돌며 둘러보고, 검출기가 준 종류가 아직 찾는 것인 `shape_*` 마커 가운데 가장 가까운 것을 고른다. 그런 마커가 없으면 `search_11` → `search_12` → `search_13` 으로 간다.
5. 그 마커 앞까지 가서 손목 깊이 그림으로 다시 재고, 집고 (정해진 동작, 정책이 그러라면 VLA), 쥐었는지 확인한다.
6. 지도 마커로 아는 그 종류의 수거함으로 가서 놓고, 손끝이 수거함 상자 안이었는지 확인한다.
7. 세 종류를 다 넣었거나 탐색 지점을 다 쓰면 `robot_home` 으로 돌아와 팔을 접고, 넣은 것과 빠진 것을 담아 `done` 을 알린다. 진행은 `recycle/status` 와 `skills/status` 로 계속 나온다.

## 차례

- [01. 시스템 짜임과 맡은 일](01-system-overview_KO.md) — 노드 지도, 누가 무엇을 맡나, PC 와 로봇에 놓는 것
- [02. 명령 하나의 처음부터 끝까지](02-command-lifecycle_KO.md) — goal 받기, 스킬 자원 확인, 정책 읽기, 실행, 결과
- [03. AI 서버와의 경계](03-ai-responsibilities_KO.md) — 검출 서버와 VLA 서버가 받고 주는 것; 물체가 지도 마커가 되는 길
- [04. 분리수거 미션 자세히](04-sorting-mission_KO.md) — 목표 고르기, 이동, 다가가기, 집기, 넣기, 다시 시도, 스킬 목록, 중요한 값
- [05. 토픽, 서비스, 액션, 취소](05-communication-and-cancel_KO.md) — 이름, 속도 명령과 팔 명령의 우선순위, 멈추기
- [06. 안전, 실패, 시험](06-safety-and-testing_KO.md) — 코드 안의 안전 확인, 시험 목록

## 설계 원칙 (목표 → 까닭)

- **판단은 미션 노드 하나가 한다.** 목표 고르기, 차례, 다시 시도, 성공 판정은 `mission_manager` 의 몫이다. AI 서버는 "이 그림에 무엇이 있나" (검출) 와 "팔의 다음 동작은 무엇인가" (VLA) 만 답한다. 그래서 AI 를 바꾸거나 꺼도 미션 규칙은 그대로다.
- **모든 기능은 스킬이다.** 스킬은 쓰는 자원 (팔, 바퀴, 그리퍼, 카메라) 을 밝히고, 자원이 겹치는 나중 요청은 거절된다 (`engine/nodes/mission/skills/skills.cpp`). 두 명령이 같은 팔을 한꺼번에 움직이지 못하게 한다.
- **숫자는 코드 밖에 둔다.** 문턱, 시간, 빠르기는 정책 YAML (`artifacts/srf_recycling_ws/configs/policy/mission/`) 에, 팔 자세는 `artifacts/srf_recycling_ws/configs/poses/manipulator.json` 에, 모델과 서버 고르기는 `artifacts/srf_recycling_ws/configs/ml/model.json` 에 있다. 명령마다 다시 읽으므로 진짜 로봇에서 다시 빌드하지 않고 맞출 수 있다.
- **AI 의 출력을 그대로 믿지 않는다.** VLA 동작은 관절 한계와 속도 한도로 자르고, 쥐었는지는 그리퍼 전류와 위치로 다시 확인한다.
- **멀리는 지도, 가까이는 눈.** 길은 지도 마커로 내고, 쥐기 직전에는 새 손목 깊이 그림 한 장으로 물체를 다시 잰다.

## 코드로 따라가기

- 미션: `engine/nodes/mission/mission_manager_node.hpp` · `mission_manager_node.cpp` · `mission_policy.hpp` · `skills/*.cpp`
- 검출 (PC 프로그램): `object-detector/object_detector_node.hpp` · `perception.hpp` · `object_marks.hpp`, 그리고 `engine/nodes/camera/gripper_mask.hpp` · `detect_ignore.hpp`
- 주행: `engine/nodes/nav/nav_cell_planner_node.hpp`
- VLA: `engine/nodes/vla/vla_pilot_node.hpp`
- 노드를 만드는 곳: `engine/engine.cpp` (로봇) · `object-detector/main.cpp` (PC)
- 시험: `tests/test_mission_manager.cpp` 와 그 밖 ([06](06-safety-and-testing_KO.md#시험))

[이 작업 폴더의 README 로](../../README_KO.md)
