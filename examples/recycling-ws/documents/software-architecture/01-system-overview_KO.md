[English](01-system-overview.md) · 한국어

# 01. 시스템 짜임과 맡은 일

[차례](README_KO.md)

## 목표

"미션 판단", "길 찾기", "VLA 로 팔 움직이기" 를 엔진 프로세스 하나 안의 서로 다른 노드로 나누고, "물체 보기" 는 PC 에서 따로 도는 프로그램으로, 무거운 신경망은 HTTP 서버로 둔다. 노드마다 자기 일만 알면 되고, 서버는 GPU 가 있는 곳이면 어디서든 돌 수 있다.

## 노드 지도

```text
엔진 (engine/engine.cpp — 진짜 로봇이면 로봇에서, 시뮬레이터면 PC 에서; 엔진은 같다)
├─ mission_manager      분리수거 미션과 모든 스킬 (판단 · 차례 · 다시 시도 · 성공 판정)
├─ vla_pilot            action vla_pick — VLA 서버의 동작 묶음을 바퀴와 팔로 보낸다                   [enable_camera 일 때]
├─ depth_processor      손목 깊이를 다듬는다 → camera/depth/image_rect_raw/process                   [enable_camera 일 때]
├─ nav_cell_planner     칸 / 통로 길 service (nav_cell/*) — viz 가 부른다                             [enable_nav2 일 때]
└─ (SRF 바탕 노드) bt_navigator · planner/controller · costmap · map_marker · move_group (MoveIt)
                   · twist_mux · velocity_smoother · collision_monitor · joint_state_mux · arm_servo …

object-detector (object-detector/main.cpp — PC 에서 도는 프로그램, ./run-object-detector.sh)
├─ object_detector             손목 RealSense 그림 → 검출 서버 → 종류와 물체 마커
└─ point_cloud_reconstruction  깊이 그림 → 3D 표면과 바닥에 놓인 물체

PC 의 HTTP 서버
├─ tools/detect_server.py         :8768  POST /detect/<model>  물체와 상자의 bbox (+ OBB 각도 · 윤곽) + AprilTag
├─ tools/vla_server.py            :8766  POST /act/<run>/<step>  SmolVLA 동작 묶음
└─ tools/cloude/cloude_ai_server.py :8769  POST /<provider>/vla  Claude · OpenCode 로 쥘 점과 관절 차례
```

지금 엔진은 AI 계획 서버를 부르지 않는다. 손으로 켜서 써 보는 것이다 ([03](03-ai-responsibilities_KO.md#ai-계획-서버-claude--opencode)).

근거: 노드 만들기는 `engine/engine.cpp` (엔진) · `object-detector/main.cpp` (PC). 서버의 기본 주소: `object-detector/object_detector_node.hpp` (`127.0.0.1:8768/detect`), `mission_policy.hpp` (VLA `pa200.local:8766/act`). viz 에서 고른 서버와 모델은 `artifacts/srf_recycling_ws/configs/ml/model.json` 에 저장되어 다시 켜도 남는다 (`engine/nodes/model_config.hpp`).

## 누가 무엇을 맡나

| 부분 | 맡는 것 | 안 맡는 것 |
|---|---|---|
| `mission_manager` (`engine/nodes/mission/`) | 명령 받기, 스킬 자원 관리, 목표 고르기, 주행 지켜보기, 다가가기, 집기 (정해진 동작), 쥠 확인, 넣기와 성공 판정, 다시 시도, 상태 알리기 | 그림 신경망, 길 찾는 알고리즘, 관절 궤적 계획 |
| `object_detector` (`object-detector/`, PC) | 그림 보내기 (12 장까지 겹쳐서), 그리퍼 · 팔 · 작은 네모 거르기, 깊이로 3D 자리 · 긴 축 · 섬 / 누움 재기, 물체와 상자의 지도 마커 넣고 빼기, `shape_*` 마커에 종류 적기 | 어느 물체를 집을지 고르기 |
| `vla_pilot` (`engine/nodes/vla/`) | VLA 서버에 본 것을 보내고 동작 묶음을 10 Hz 로 바퀴와 팔에 내리기, 관절 보정 더하기, 서버 상태 재기 (`/health`) | 쥠과 성공 판정 (미션이 한다) |
| `nav_cell_planner` (`engine/nodes/nav/`) | 칸 / 통로 그래프의 가장 짧은 길 (Dijkstra) → 거쳐 갈 점, viz 용. 미션은 이제 쓰지 않고 자기 Nav2 goal 을 보낸다 | 장애물 피하기 (Nav2 costmap 이 한다) |
| Nav2 (`bt_navigator` …) | 거쳐 갈 점을 따라 가기, costmap 의 obstacle layer 로 상자와 사람 피하기 | goal 고르기 |
| MoveIt (`move_group`) | 팔 관절 goal 과 손끝 goal 까지의 궤적 | 어디를 집을지 |
| 검출 서버 | bbox, 종류, 각도, 윤곽, 태그 | 3D 와 이어 보기 (`object_detector` 가 한다) |
| VLA 서버 | 그림 + 상태 → 50 걸음 동작 `[v, w, j1~4, grip, done]` | 언제 멈출지 (vla_pilot 과 미션이 끊는다) |
| AI 계획 서버 | 그림 + 상태 → 물체 네모, 섬 / 누움, 몸을 조금 옮기기, 관절 차례 | 실행 (지금 엔진에서 부르는 곳이 없다) |

## 바퀴 명령과 팔 명령이 섞이지 않게

여러 노드가 같은 바퀴와 팔을 움직이므로 우선순위 mux 를 둔다.

- 바퀴: `twist_mux` — teleop 100 > `cmd_vel_recycle` 50 (미션, vla_pilot) > `cmd_vel_nav` 10 (Nav2) (`engine/engine.cpp`). 미션은 수거함이나 물체로 다가갈 때 Nav2 를 취소하지 않고 위에서 잠깐 덮는다.
- 팔: `joint_state_mux` — teleop 100 > 미션 50 (`arm_joint_command_mission`: 가면서 고개 움직이기, vla_pilot) > servo 40 (`arm_servo/joint_target`: 따라보기) > MoveIt 10 (`engine.cpp`).
- `collision_monitor` 는 `cmd_vel_recycle` 을 보지 않는다 — 물체와 수거함으로 일부러 다가가는 걸음이라 막으면 안 된다. 대신 미션이 라이다를 보고 스스로 멈춘다 (`engine.cpp`).

## 어디서 도나

- 엔진 (모든 노드): 진짜 로봇이면 로봇 (Pi), 시뮬레이터면 PC.
- `object-detector`: 로봇이든 시뮬레이터든 늘 PC.
- 서버: 검출과 VLA 는 GPU PC (기본 `pa200`), AI 계획 서버는 PC. 켜는 스크립트는 `run-detect-server.sh` · `run-vla-server.sh` · `tools/run-cloude.sh`.
- `run-llm-server.sh` 와 `run-vlm-server.sh` (LLM, VLM 서버) 스크립트는 저장소에 있지만 **지금 이 서버를 부르는 엔진 노드는 없다** ([03](03-ai-responsibilities_KO.md#llm--vlm)).

[다음: 명령 하나의 처음부터 끝까지 →](02-command-lifecycle_KO.md)
