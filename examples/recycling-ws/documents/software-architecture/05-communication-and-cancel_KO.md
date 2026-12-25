[English](05-communication-and-cancel.md) · 한국어

# 05. 토픽, 서비스, 액션, 취소

[차례](README_KO.md)

## 무엇을 언제 쓰나

| 방법 | 쓰는 곳 | 예 |
|---|---|---|
| 액션 | 오래 걸리고 취소와 결과가 필요한 일 | `recycle`, `vla_pick`, `navigate_through_poses`, `move_action` |
| 서비스 | 짧게 묻고 답하기 | `recycle/stop`, `skills/stop`, `object_detector/set_watch` |
| 토픽 | 상태, 센서, 명령이 계속 흐르는 것 | `recycle/status`, `object_detector/seen`, `cmd_vel_recycle` |
| HTTP | 엔진 밖의 AI 서버 | 검출 서버와 VLA 서버 |

`recycle` 과 `vla_pick` 의 goal, feedback, 결과는 모두 String (JSON 또는 문장) 이다. 네트워크 codec 은 로봇과 viz-web 양쪽에서 `register_recycle_action_codec()` 으로 등록한다 (`mission_manager_node.hpp`).

## 이름

### mission_manager (`mission_manager_node.cpp`)

| 종류 | 이름 | 내용 |
|---|---|---|
| 액션 서버 | `recycle` | goal = 명령 문장 또는 `{"skill", …}` · 결과 = `{command, ok, state, detail|error, policy, …}` |
| 서비스 | `recycle/stop` (Trigger) | 모든 스킬 멈추기 |
| 서비스 | `skills/stop` (String `{"skill"}`) | 스킬 하나 멈추기 |
| 서비스 | `recycle/policies` (String) | 정책 파일 목록 `{default, policies:[{name, vla, url, fallback, warnings}]}` |
| 내기 | `recycle/status` (latched) | `{state, command, detail, phase, target}` |
| 내기 | `skills/status` (latched, 바뀔 때 + 1 s 마다) | 스킬마다 상태 · 진행 글 · 결과 · 자원, 마지막 거절, 자세와 행동 목록 |
| 내기 | `cmd_vel_recycle` | 수거함과 물체로 다가가는 걸음, 몸을 조금 고치기 (twist_mux 50) |
| 내기 | `arm_joint_command_mission` | 가면서 고개 움직이기 (joint_state_mux 50) |
| 내기 | `arm_servo/joint_target` | 그림을 보며 따라가기 (mux 40) |
| 내기 | `object_detector/lock` | 잡고 있는 track 번호 (viz 의 LOCK 표시) |
| 내기 | `buzzer/play` | 단계 소리 (`mission_start` · `mission_pick` …) |
| 받기 | `map` · `map_markers` · `scan` · `joint_states` · `object_detector/seen` · `object_detector/tracks` · `object_detector/shapes` · `object_detector/held` | |
| 부르기 | 액션 `navigate_through_poses` · `move_action` · `vla_pick` | |
| 부르기 | 서비스 `object_detector/set_watch` · `shape_lock` · `set_shape_class` · `remember` · `forget`, `map_marker/upsert` · `remove` (표시 `target_object` · `goal_point` · `goal_circle`) | |

### object_detector (`object-detector/object_detector_node.hpp`, PC 에서 도는 프로그램)

| 종류 | 이름 | 내용 |
|---|---|---|
| 서비스 | `object_detector/watch` (Trigger, 켜고 끄기) · `set_watch` (SetBool) | 검출 켜기 / 끄기 |
| 서비스 | `object_detector/model` (String `{name}` 또는 `{url}`) | 검출 모델과 서버 고르기 → `model.json` |
| 서비스 | `object_detector/remember` · `forget` | 기억 마커 |
| 서비스 | `object_detector/shape_lock` (`{name}`) · `shape_reset` (`{name}`) · `set_shape_class` (`{name, class}`) | shape 마커: 미션이 노리는 것 · 다시 재기 · 종류 적기 |
| 내기 | `object_detector/seen` | 프레임마다 `{camera, stamp, objects[{category, label, bbox, angle, base, axis_yaw, elongation, size, pose, track{id,state,confidence}, locked?}], tags, gripper, ignore_mask}` |
| 내기 | `object_detector/tracks` (latched) | 이어 본 것 모두 |
| 내기 | `object_detector/shapes` | 깊이로 찾은 바닥의 물체 `{stamp, gripper?, shapes[{base, axis, elongation, size, id 또는 rejected}]}` |
| 내기 | `object_detector/status` (latched) | 켜짐 / 꺼짐 · 오류 · 1 초당 프레임 · 왕복 시간 · 마지막 답 · 서버 `/health` |
| 내기 | `camera/fov` (latched) | 시야 (viz 가 그린다) |
| 부르기 | `map_marker/upsert` · `remove` | 물체 마커 |

### vla_pilot (`vla_pilot_node.hpp`)

| 종류 | 이름 | 내용 |
|---|---|---|
| 액션 서버 | `vla_pick` | goal `{task, url, target, execute_steps, hz, timeout_s}` · 결과 `{ok, reason, steps, requests, mean_ms}` |
| 서비스 | `vla_pilot/model` (String) | VLA 서버와 모델, 집는 방법 (`pick_mode`), AI 계획 서버 (`planner_url`) 를 `model.json` 에 적는다 |
| 내기 | `vla_pilot/status` (latched) | 진행, 마지막 결과, 묻고 답한 통계, VLA 서버와 AI 계획 서버의 `/health` (3 s 마다) |
| 내기 | `cmd_vel_recycle` · `arm_joint_command_mission` | VLA 동작 |

### nav_cell_planner (`nav_cell_planner_node.hpp`)

`nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` (String JSON). viz 가 칸 단위 길을 미리 보고 보낼 때 쓴다. 미션은 쓰지 않는다: 자기 goal 을 Nav2 에 보낸다.

### viz 쪽 (`viz/web/main.cpp`)

브라우저는 SRF 를 바로 못 부르므로 viz-web 서버의 RPC 를 거친다: `recycle/start` (→ 액션 `recycle`), `recycle/stop`, `skills/stop`, `recycle/policies`, `nav_cell/*`, `object_detector/model`, `vla_pilot/model`. 화면은 `recycle/status` · `skills/status` · `object_detector/seen` · `object_detector/status` · `vla_pilot/status` · `map_markers` 를 받는다 (`viz/web/www/plugins/recycle.js` · `mission.js` · `manipulator.js`).

## 우선순위 mux — 까닭

미션, VLA, Nav2, MoveIt, 사람의 teleop 이 모두 같은 바퀴와 팔을 움직인다. 명령을 취소하고 다시 보내는 대신 **우선순위 mux** 가 잠깐 덮는다.

- 바퀴 `twist_mux`: teleop 100 > `cmd_vel_recycle` 50 > `cmd_vel_nav` 10 (제한 시간 0.5 s · 0.3 s) (`engine/engine.cpp`). 그래서 미션이 수거함으로 다가가는 동안 Nav2 의 길을 그대로 둘 수 있다.
- 팔 `joint_state_mux`: teleop 100 > 미션 50 > servo 40 > MoveIt 10 (`engine.cpp`). 고개를 잡고 있던 뒤에는 MoveIt 동작 전에 mux 의 제한 시간 (0.6 s, `lockon.release_wait_s`) 을, 주행 트래킹이 servo 를 쓰고 있었으면 1.1 s 를 기다린다 — 안 그러면 궤적의 앞부분이 먹혀 팔이 튀었다 (`mission_manager_node.cpp`).

## 취소와 멈춤

```mermaid
flowchart LR
  A[recycle/stop] -->|generation_ +1 · 계속 도는 스킬에 멈춤 신호| G
  B[skills/stop 팔·바퀴 스킬] -->|generation_ +1| G
  C[새 명령 run_skill] -->|generation_ +1| G
  D[home 명령] -->|generation_ +1 · 자원이 풀리기를 10 s 기다림| G
  E[액션 취소] -->|is_cancel_requested| G
  F[E-STOP] -->|generation_ +1 · 계속 도는 스킬에 멈춤 신호| G
  G[alive = false] --> H[nav goal 취소 · MoveIt goal 취소 · vla_pick 취소 · 바퀴 0]
```

- **generation**: `run_skill()` 이 시작할 때 `generation_` 을 올리고 그 값을 들고 간다. 기다리는 고리마다 `alive(handle, generation)` (= 숫자가 그대로이고 액션 취소가 없었다) 을 보고, 거짓이면 자기 아래 goal 을 취소하고 나간다 (`mission_manager_node.hpp`).
- **팔 · 바퀴 스킬은 한 번에 하나씩** 돌아서 generation 하나면 된다. 자원을 잡지 않고 계속 도는 스킬 (`drive_track` · `grip_check`) 은 저마다 자기 멈춤 깃발을 쓴다.
- 도는 것이 없으면 `recycle/stop` 은 `false, "하던 미션이 없다"` 를 준다.
- **E-STOP** (`arm/stop`) 은 MoveIt 궤적만이 아니라 미션도 끝낸다 ([06](06-safety-and-testing_KO.md#사람이-세우기-e-stop)).
- 멈추면 로봇은 **그 자리에 있는다** (팔은 마지막 자세). 처음으로 돌아가려면 `중지하고 처음위치로` 를 쓴다.
- 자기 goal 이 취소되면 `vla_pilot` 은 바퀴를 세우고 `reason: cancel` 로 끝난다 (`vla_pilot_node.cpp`).

[이전: 분리수거 미션](04-sorting-mission_KO.md) · [다음: 안전과 시험](06-safety-and-testing_KO.md)
