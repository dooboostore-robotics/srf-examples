[English](02-command-lifecycle.md) · 한국어

# 02. 명령 하나의 처음부터 끝까지

[차례](README_KO.md)

## 목표

명령이 들어와서 끝날 때까지: (1) 두 명령이 같은 팔이나 바퀴를 한꺼번에 쓰지 않고, (2) 언제든 멈출 수 있고, (3) 진행이 화면에 보인다.

## 차례 (예: "분리수거해")

```mermaid
sequenceDiagram
  actor U as 사용자
  participant W as viz 웹 (recycle.js · mission.js)
  participant S as viz-web 서버 (viz/web/main.cpp)
  participant M as mission_manager
  participant D as object_detector (PC)
  participant N as bt_navigator
  participant A as move_group (MoveIt)

  U->>W: 분리수거 단추
  W->>S: RPC recycle/start {text:"분리수거해"}
  S->>M: 액션 recycle goal (String)
  M->>M: goal 콜백: 스킬 이름 · 자원 확인 (겹치면 거절)
  S-->>W: {accepted, goal_id}
  M->>M: run → skills_.start → run_skill
  M->>M: 팔 자세 · 정책 YAML · 겨냥 보정 · model.json 다시 읽기
  M->>D: 서비스 object_detector/set_watch(true)
  D-->>M: 토픽 object_detector/seen · shapes, map_markers (shape_*)
  M->>N: 액션 navigate_through_poses
  M->>A: 액션 move_action (자세 · 손끝)
  M-->>W: 토픽 recycle/status (state · phase · detail)
  M-->>W: 토픽 skills/status (스킬 표 · 1 s 마다)
  M-->>S: 액션 결과 {ok, state, detail|error, policy}
```

## 단계별로

1. **받기** — viz 는 SRF 액션을 바로 못 부르므로 viz-web 서버의 RPC `recycle/start` 를 거친다. 본문이 `{skill, …}` 이면 JSON 그대로, 아니면 `text` 를 goal 로 보낸다 (`viz/web/main.cpp`).
2. **goal 콜백 (받을지 말지)** — 문장 → 스킬 이름 (`skill_of`, `mission_manager_node.cpp`). 이 스킬이 쓸 자원 (팔, 바퀴, 그리퍼) 을 다른 스킬이 쓰고 있으면 goal 을 **거절** 하고 까닭을 `skills/status` 의 `rejected` 에 적는다. `home` 과 모르는 명령은 일단 받는다 (`mission_manager_node.cpp`). 한꺼번에 도는 goal 은 5 개까지 (가면서 보기 같은 카메라 스킬은 팔 스킬과 나란히 돈다).
3. **실행 (`run`)** — 모르는 명령은 `failed` 로 끝난다. `grip_check` · `drive_track` · `remember` 는 팔도 바퀴도 잡지 않고 따로 돈다. `home` 은 먼저 하던 것을 멈추고 자원이 풀리기를 10 s 까지 기다린다. 나머지는 `skills_.start()` 가 사용중으로 적고 `run_skill()` 로 간다 (`mission_manager_node.cpp`).
4. **준비 (`run_skill`)** — `generation_` 을 하나 올린다 (돌던 것은 이 숫자가 바뀐 것을 보고 멈춘다). 팔 자세와 동작 (`manipulator.json`), 정책 YAML, 그리퍼 겨냥 보정 (`artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json`), 집는 방법 (`model.json planner.mode`) 을 **명령마다 다시 읽는다** (`mission_manager_node.cpp`). 센 차례: 정책 파일 < model.json < 명령에 붙인 것.
5. **스킬 실행** — 맞는 `skill_*` 을 부르고 (`mission_manager_node.cpp`), `recycle` 이면 미션 고리를 돈다 ([04](04-sorting-mission_KO.md)).
6. **끝** — `finish()` 가 단계를 비우고, `recycle` 이면 끝남 / 실패 소리를 내고, 마지막 상태를 `recycle/status` 로 낸다. 결과 JSON `{command, ok, state, detail|error, policy, …}` 은 액션 결과로 돌아가고, 스킬 표에는 완료, 실패, 중지로 남는다 (`mission_manager_node.cpp`). 예외 (자세가 없는 등) 도 잡아서 스킬이 사용중인 채로 남지 않는다.

## 상태 값

| 어디 | 값 |
|---|---|
| `recycle/status` 의 `state` | `idle` · `running` · `done` · `failed` · `stopped` (`mission_manager_node.hpp`) |
| `recycle/status` 의 `phase` | `탐색 지점` · `둘러보기` · `보기` · `다가가기` · `줍기` · `넣기` · `bin 이동` · `던지기` 또는 `bin 접근` · `place` (스킬 하나만 시키면 `이동` · `치우기` · `트래킹` … 도 나온다) |
| 스킬 상태 (`skills/status`) | `대기` · `사용중` · `완료` · `실패` · `중지` (`skills/skills.hpp`) |
| 액션 결과의 `state` | `done` · `failed` · `stopped` · `rejected` |

## 켤 때

엔진이 켜지거나 OpenCR 이 다시 켜지면 (`joint_states` 가 5 s 넘게 끊겼다가 돌아오면) 팔을 접는다 — 자세 스킬 `stow`, 3 s 간격으로 5 번까지 (`mission_manager_node.cpp`). 다른 스킬이 팔을 쓰고 있으면 그 스킬에 맡긴다.

[이전: 시스템 짜임](01-system-overview_KO.md) · [다음: AI 서버와의 경계](03-ai-responsibilities_KO.md)
