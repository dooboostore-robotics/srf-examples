English · [한국어](README_KO.md)

# Recycling Workspace Software Architecture

> Scope: how the mission, detection, navigation and VLA nodes in `recycling-ws` work together. For the engine base layer (hardware, sensors, SRF framework), see [../engine.md](../engine.md).
> Everything here reflects the current source code. For a summary of the mission rules, see [../mission.md](../mission.md).

## The big picture

```mermaid
flowchart LR
  UI[viz web<br/>Recycle tab · mission panel] -->|RPC recycle/start| WEB[viz-web server]
  WEB -->|action recycle| M[mission_manager]
  UI -->|service recycle/stop · skills/stop| M
  M -->|service object_detector/set_watch| D[object_detector<br/>its own program on the PC]
  D -->|HTTP POST /detect/model| DS[(detection server<br/>tools/detect_server.py :8768)]
  D -->|topic object_detector/seen · shapes| M
  D -->|service map_marker/upsert · remove| MK[map_marker]
  MK -->|topic map_markers| M
  M -->|action navigate_through_poses| NAV[bt_navigator / Nav2]
  M -->|action move_action| MV[MoveIt move_group]
  M -->|action vla_pick| V[vla_pilot]
  V -->|HTTP POST /act/model| VS[(VLA server<br/>tools/vla_server.py :8766)]
  M -->|topic recycle/status · skills/status| UI
```

### One "sort the recycling" command

1. viz calls RPC `recycle/start {text}`, and the viz-web server sends a goal to action `recycle` (`viz/web/main.cpp`).
2. `mission_manager` maps the sentence to skill `recycle` and checks that no other skill is using the arm, wheels or gripper (`engine/nodes/mission/mission_manager_node.cpp`).
3. It reloads the policy YAML, arm poses and gripper aiming offset (`mission_manager_node.cpp`).
4. It turns detection on (`object_detector/set_watch`), turns once on the spot to look around, and picks the nearest `shape_*` marker whose type (from the detector) is still wanted. With no such marker it goes on to `search_11` → `search_12` → `search_13`.
5. It drives up to that marker, measures it again with the wrist depth image, picks it (script, or VLA when the policy says so) and confirms the grasp.
6. It drives to the bin for that type, known from its map marker, releases, and checks that the fingertips were inside the bin box.
7. Once all three types are in, or all search points are used up, it returns to `robot_home`, folds the arm and reports `done` with what was placed and what is missing. Progress is published continuously on `recycle/status` and `skills/status`.

## Contents

- [01. System layout and roles](01-system-overview.md) — node map, who owns what, PC and robot placement
- [02. Lifecycle of one command](02-command-lifecycle.md) — goal intake, skill resource check, policy loading, execution, result
- [03. Boundaries with the AI servers](03-ai-responsibilities.md) — what the detection and VLA servers take and return; how objects become map markers
- [04. Recycling mission in detail](04-sorting-mission.md) — target selection, driving, approaching, picking, placing, retries, skill list, key parameters
- [05. Topics, services, actions and cancel](05-communication-and-cancel.md) — names, velocity and arm command priorities, stopping
- [06. Safety, failure and testing](06-safety-and-testing.md) — safety checks in the code, test list

## Design principles (goal → reason)

- **One mission node makes the decisions.** `mission_manager` owns target selection, ordering, retries and success judgement. The AI servers only answer "what is in this image" (detection) and "what is the next arm motion" (VLA). That way the mission rules stay the same when the AI is swapped out or turned off.
- **Every feature is a skill.** A skill declares the resources it uses (arm, wheels, gripper, camera), and a later request whose resources overlap is rejected (`engine/nodes/mission/skills/skills.cpp`). This prevents two commands from moving the same arm at once.
- **Numbers live outside the code.** Thresholds, timings and speeds are in the policy YAML (`artifacts/srf_recycling_ws/configs/policy/mission/`), arm poses in `artifacts/srf_recycling_ws/configs/poses/manipulator.json`, model and server choices in `artifacts/srf_recycling_ws/configs/ml/model.json`. They are reloaded on every command, so they can be tuned on the real robot without a rebuild.
- **AI output is never trusted as-is.** VLA actions are clipped to joint limits and velocity caps, and grasps are re-checked using gripper current and position.
- **Map for far, eyes for near.** Routes use map markers; right before grasping, the object is measured again in one fresh wrist depth image.

## Following it in code

- Mission: `engine/nodes/mission/mission_manager_node.hpp` · `mission_manager_node.cpp` · `mission_policy.hpp` · `skills/*.cpp`
- Detection (PC program): `object-detector/object_detector_node.hpp` · `perception.hpp` · `object_marks.hpp`, with `engine/nodes/camera/gripper_mask.hpp` · `detect_ignore.hpp`
- Navigation: `engine/nodes/nav/nav_cell_planner_node.hpp`
- VLA: `engine/nodes/vla/vla_pilot_node.hpp`
- Where nodes are created: `engine/engine.cpp` (robot) · `object-detector/main.cpp` (PC)
- Tests: `tests/test_mission_manager.cpp` and others ([06](06-safety-and-testing.md#tests))

[Back to the workspace README](../../README.md)
