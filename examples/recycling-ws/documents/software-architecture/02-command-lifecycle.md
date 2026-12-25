English · [한국어](02-command-lifecycle_KO.md)

# 02. Lifecycle of one command

[Architecture contents](README.md)

## Goal

From the moment a command arrives until it ends: (1) no two commands use the same arm or wheels at once, (2) it can be stopped at any time, and (3) progress is visible on screen.

## Sequence (example: "분리수거해" — "sort the recycling")

```mermaid
sequenceDiagram
  actor U as User
  participant W as viz web (recycle.js · mission.js)
  participant S as viz-web server (viz/web/main.cpp)
  participant M as mission_manager
  participant D as object_detector (PC)
  participant N as bt_navigator
  participant A as move_group (MoveIt)

  U->>W: Recycle button
  W->>S: RPC recycle/start {text:"분리수거해"}
  S->>M: action recycle goal (String)
  M->>M: goal callback: skill name · resource check (reject on overlap)
  S-->>W: {accepted, goal_id}
  M->>M: run → skills_.start → run_skill
  M->>M: reload arm poses · policy YAML · aiming offset · model.json
  M->>D: service object_detector/set_watch(true)
  D-->>M: topic object_detector/seen · shapes, map_markers (shape_*)
  M->>N: action navigate_through_poses
  M->>A: action move_action (pose · fingertip)
  M-->>W: topic recycle/status (state · phase · detail)
  M-->>W: topic skills/status (skill table · every 1 s)
  M-->>S: action result {ok, state, detail|error, policy}
```

## Step by step

1. **Intake** — viz cannot call SRF actions directly, so it goes through the viz-web server's RPC `recycle/start`. If the body is `{skill, …}` it is sent as JSON as-is; otherwise `text` is sent as the goal (`viz/web/main.cpp`).
2. **Goal callback (accept or not)** — sentence → skill name (`skill_of`, `mission_manager_node.cpp`). If another skill is using a resource this skill needs (arm, wheels, gripper), the goal is **rejected** and the reason is recorded under `rejected` in `skills/status`. `home` and unknown commands are accepted for now (`mission_manager_node.cpp`). Up to 5 goals can run at once (camera skills such as drive tracking run alongside arm skills).
3. **Run (`run`)** — an unknown command ends as `failed`. `grip_check` · `drive_track` · `remember` hold neither arm nor wheels and run separately. `home` first stops whatever is running and waits up to 10 s for resources to be released. Everything else is marked in use by `skills_.start()` and goes to `run_skill()` (`mission_manager_node.cpp`).
4. **Prepare (`run_skill`)** — increments `generation_` (a running run sees this number change and stops). Arm poses and actions (`manipulator.json`), the policy YAML, the gripper aiming offset (`artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json`) and the pick method (`model.json planner.mode`) are **reloaded on every command** (`mission_manager_node.cpp`). Precedence: policy file < model.json < command arguments.
5. **Skill execution** — calls the matching `skill_*` (`mission_manager_node.cpp`), or for `recycle`, the mission loop ([04](04-sorting-mission.md)).
6. **End** — `finish()` clears the phase, plays the done/failed sound for `recycle`, and publishes the final state on `recycle/status`. The result JSON `{command, ok, state, detail|error, policy, …}` goes back as the action result and stays in the skill table as done, failed or stopped (`mission_manager_node.cpp`). Exceptions (e.g. a missing pose) are caught so the skill is never left marked in use.

## State values

| Where | Values |
|---|---|
| `recycle/status` `state` | `idle` · `running` · `done` · `failed` · `stopped` (`mission_manager_node.hpp`) |
| `recycle/status` `phase` | `탐색 지점` (to a search point) · `둘러보기` (turning to look around) · `보기` (looking) · `다가가기` (approach) · `줍기` (pick up) · `넣기` (put in) · `bin 이동` (to bin) · `던지기` (toss) or `bin 접근` (bin approach) · `place` (single skills add `이동` (move) · `치우기` (clear away) · `트래킹` (track) …) |
| Skill state (`skills/status`) | `대기` (idle) · `사용중` (in use) · `완료` (done) · `실패` (failed) · `중지` (stopped) (`skills/skills.hpp`) |
| action result `state` | `done` · `failed` · `stopped` · `rejected` |

## On startup

When the engine starts or the OpenCR restarts (`joint_states` drops for more than 5 s and then comes back), the arm is folded — pose skill `stow`, up to 5 times at 3 s intervals (`mission_manager_node.cpp`). If another skill is using the arm, it is left to that skill.

[Previous: system layout](01-system-overview.md) · [Next: boundaries with the AI servers](03-ai-responsibilities.md)
