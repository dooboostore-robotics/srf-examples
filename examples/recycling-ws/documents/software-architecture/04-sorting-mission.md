English · [한국어](04-sorting-mission_KO.md)

# 04. Recycling mission in detail

[Architecture contents](README.md) · Rule summary: [../mission.md](../mission.md)

The mission is the skill `recycle` (`engine/nodes/mission/skills/recycle.cpp`). It is a loop over other skills — approach, fine approach, pick, place — each of which can also be run alone from viz.

## Overall flow

```mermaid
flowchart TD
  A[start: wanted = can · pet · paper<br/>detection on] --> S[next spot: here → search_11 → search_12 → search_13]
  S --> L[turn once on the spot, look up to 2 s]
  L --> C{nearest shape marker<br/>of a wanted type?}
  C -->|none| S
  C -->|found| P[approach → fine approach by depth]
  P -->|2 failures: skip it| C
  P --> G[pick, up to 3 tries]
  G -->|3 failures: skip it| C
  G -->|holding| D[place: toss or set into the bin]
  D -->|in the bin: type done| C
  D -->|dropped: look again| C
  S -->|all spots used or all types placed| H[robot_home → stow → done]
```

## 1. Looking and choosing

- **Spots** — the place where the robot stands, then `search_11` · `search_12` · `search_13`. The other `search_*` markers are not visited. A spot without a marker, or one it cannot reach, is passed over with a warning in the log.
- **Look around** — at each spot the wrist is raised 0.35 rad from the driving pose and the body turns 90° four times. It does not turn when a wall or box is within 0.26 m of the body. Then it looks for up to 2 s; a marker that already has a type and was seen at least 5 times from at least 2 directions ends the wait at once.
- **Target** — the nearest `shape_*` marker whose `class` is a wanted type. Left out: no type yet, boxes, types already placed, anything taller than 18 cm, and anything within 12 cm of a spot on the skip list.
- **Failures are counted by place** (within 12 cm), not by marker number, because a marker that disappears comes back with a new number.

## 2. Driving (`drive`)

- **Where to stand** — of 72 points on a circle around the goal (30 cm, 50 cm for a bin), the one where the robot's footprint covers the most free map cells, and the nearest of those. For a lying object the two ends of its long axis come first; for a bin, the direction of its approach marker. viz shows the circle and the chosen point (`goal_circle` · `goal_point`).
- The goals go to `bt_navigator`'s `navigate_through_poses`. Nav2 stops within 20 cm, so the last bit is driven straight.
- **Head** — driving to an object, joint1 and joint4 keep the camera on its marker.
- **Something in the way** — a box right in front (not a map wall, not a bin, not the target itself) is swept aside with the arm, and after 8 s without moving up to 3 more times. A wall in front: it backs off, and after the second time it goes around through a point away from the wall.
- **Giving up** — less than 5 cm in 20 s, or more than one full turn within 30 cm. When Nav2 reports that it is stuck, it backs off and tries again twice (`drive.stuck_retries`).
- **While carrying** — an empty hand for more than 1 s means the object was dropped. The arm then sweeps the top of the chassis in case it landed there.
- An `error_code` in the result counts as failure even if the action itself says `Succeeded`.

## 3. Approaching and picking

```mermaid
flowchart TD
  A[approach: drive to the marker] --> F[fine approach: measure in one depth image]
  F --> Q{can the arm reach it<br/>along its long axis?}
  Q -->|no| R[reorder: pull it free with the arm] --> F
  Q -->|yes| T{type known?}
  T -->|box or already placed| X[skip]
  T -->|wanted| V{pick.vla.enabled}
  V -->|no| K[script: above → down → close → lift]
  V -->|yes| W[VLA, 3 tries]
  W -->|no grasp, fallback| K
  W --> H{holding?}
  K --> H
```

- **Fine approach** (`approach_fine`) — looks down at the object, measures its center, top and long axis in the current depth image, and asks the arm kinematics whether it can be grasped there. In the mission the robot does not circle around for a better angle: it may move straight in once, and if the answer is still "cannot grasp" the arm straightens the object (`reorder_depth`) and it measures once more.
- **Type** — votes from the detector during the approach. If the type stays unknown and only one type is left, it is taken to be that one; otherwise it counts as a failure, and after three the object is skipped.
- **Script** (`skills/pick.cpp`) — wrist at 88° for a standing object, 60° for a lying one. Go 8 cm above with the gripper open → down → close and hold 0.5 s → lift slowly → driving pose with the gripper kept closed.
- **VLA** — see [03](03-ai-responsibilities.md#vla-server--vla_pilot).
- **Holding?** — gripper current of 0.30 A or more (`pick.hold_current_a`). Without a current reading, a gripper that did not close fully (−8 mm) means holding.

## 4. Placing (`deliver`)

1. Finds the `role=bin_approach` marker and the `kind=bin` zone of that type and drives there. Fails if either is missing.
2. **Toss** — with probability `deliver.toss_ratio` (0.5) it stands so that the bin center is 0.30 m ahead, swings the arm and opens the gripper on the way. Paper is never tossed (`toss_paper: false`): it does not fly far enough. A new marker in front of the bin within 4 s means it landed outside.
3. **Set in** — otherwise it closes in at 3 cm/s until the bin front is 0.17 m away (lidar; the map's bin zone if the object hides it), moves the hand over the bin, 6 cm above its rim, and opens. It counts as placed only if the fingertips were inside the bin zone + 1 cm.
4. It leaves the way it came in: straight back to the point where it entered.

## 5. Retries and finish

| What failed | What happens |
|---|---|
| approach or fine approach | 2 times for one place, then skip it |
| type stays unknown · pick | 3 times, then skip it |
| place, still holding | two more tries without putting it down; then it is released, and skipped after 3 |
| dropped on the way or next to the bin | the nearest marker is chosen again, that object included |
| no target left at this spot | next spot |

Once all three types are placed, or all spots are used, it turns detection off, drives to `robot_home` and folds the arm. **The state is `done` in both cases**: read `placed` and `missing` in the result to see what is really in the bins.

## Skill list

`engine/nodes/mission/skills/skills.cpp`. A goal is a sentence or `{"skill": name, …}`. Rejected if a running skill uses the same resources (excluding the camera).

| Skill | Name | Resources | Continuous? | What it does · arguments | Code |
|---|---|---|---|---|---|
| `recycle` | 분리수거 (Recycle) | arm · wheels · gripper · camera | | this document | `skills/recycle.cpp` |
| `approach` | 3D 마커 중 가까운 곳으로 접근 (Go to the nearest 3D marker) | arm · wheels · camera | | `{target?}` — drives to that shape marker, or the nearest | `skills/approach.cpp` |
| `approach_fine` | 3D lockon 마커 접근(depth) (Fine approach) | arm · wheels · camera | | `{moves?}` — measures by depth and moves until the arm can reach it (9 moves; the mission uses 0) | `skills/approach.cpp` |
| `reorder_depth` | 3D lockon 마커 재정렬(depth) (Straighten) | arm · gripper | | pulls an object away from a wall or corner | `skills/reorder.cpp` |
| `pick_depth` | 3D lockon 마커 pick(depth) (Pick) | arm · gripper | | picks it where it lies; the body does not move | `skills/pick.cpp` |
| `pick_vla` | 3D lockon 마커 pick(VLA) (Pick with VLA) | arm · gripper | | the same by VLA only, without a fallback | `skills/pick.cpp` |
| `place` | 넣기 (Place) | arm · wheels · gripper · camera | | `{category?}` puts the held object in that bin (`deliver`) | `skills/grip.cpp` |
| `bin_approach` | pick 한 것의 회수통 approach 로 이동 (Go to its bin) | arm · wheels · gripper | | step 1 of placing | `skills/grip.cpp` |
| `bin_close` | 회수통으로 approach (Close in on the bin) | arm · wheels · gripper | | up to the bin front | `skills/grip.cpp` |
| `bin_place` | 회수통에 place (Set into the bin) | arm · wheels · gripper | | release over the bin | `skills/grip.cpp` |
| `home` | 처음 위치로 (Go home) | arm · wheels · gripper | | Stops whatever is running, `robot_home` → stow | `mission_manager_node.cpp` |
| `track` | 트래킹 (Track) | arm · gripper · camera | yes | Image servoing with all four arm joints to put the object on the + between the fingers | `skills/track.cpp` |
| `drive_track` | 주행 트래킹 (Drive track) | camera | yes | Keeps the driving pose and turns only joint1 to put the object on the + (runs alongside driving) | `skills/drive_track.cpp` |
| `goto` | 이동 (Go to) | arm · wheels · gripper | | `{x, y, yaw?}` or `{marker}` — the same `drive()` as the mission | `skills/goto.cpp` |
| `look_around` | 둘러보기 (Look around) | arm · wheels · gripper · camera | | Sweeps joint1 end to end at three arm heights; if a side is still unseen, turns the body half a turn. Result = new markers | `skills/look_around.cpp` |
| `clear` | 치우기 (Clear) | arm · wheels · gripper · camera | | Closes in on whatever blocks within 0.6 m in front of the body, measures it with depth and sweeps it aside with the arm | `skills/clear.cpp` |
| `pose` | 자세 (Pose) | arm · gripper | | `{name}` — a `manipulator.json` pose (stow · cruise) | `skills/pose.cpp` |
| `action` | 행동 (Action) | arm · gripper | | `{name}` — a `manipulator.json` actions pose sequence (push/pull/knock_…) | `skills/action.cpp` |
| `grip_check` | 잡기 확인 (Grip check) | none | yes | Every 1 s: grasped / empty / unknown + gripper mm + held type | `skills/grip.cpp` |
| `remember` | 기억 (Remember) | none | | `{name, x?, y?, yaw?, category?, forget?}` adds or removes a memory marker | `mission_manager_node.cpp` |

## Key parameters

`artifacts/srf_recycling_ws/configs/policy/mission/default.yaml` (descriptions and ranges in `schema.yaml`, code defaults in `engine/nodes/mission/mission_policy.hpp`).

| Value | Default | Meaning |
|---|---|---|
| `search.body_turn_speed` | 0.5 | turning speed while looking around (rad/s) |
| `drive.stall_s` / `stall_move_m` | 20 / 0.05 | Stall monitoring |
| `drive.spin_limit_deg` / `spin_radius_m` | 360 / 0.30 | Spin-in-place monitoring |
| `drive.stuck_retries` | 2 | New attempts after Nav2 reports it is stuck |
| `lockon.pick_x_m` | 0.22 | Preferred distance to the object when picking (15 cm from the front edge of the body) |
| `pick.grip_open` / `grip_closed` | 0.0175 / -0.010 | Gripper (m). 19 mm hits the end stop and overloads |
| `pick.hold_current_a` | 0.30 | Grasp current |
| `pick.pre_grasp_m` | 0.08 | Height above the grasp point before going down |
| `pick.vla.enabled` / `attempts` / `fallback` | false / 3 / true | VLA picking |
| `pick.vla.execute_steps` / `hz` / `timeout_s` | 2 / 10 / 40 | VLA re-query interval · rate · limit |
| `pick.vla.url` | `http://pa200.local:8766/act` | VLA server (model.json `vla.url` takes precedence if set) |
| `deliver.bin_stop_m` / `inside_margin_m` / `backoff_m` | 0.17 / 0.01 / 0.05 | Placing |
| `deliver.toss_ratio` / `toss_center_m` / `toss_paper` | 0.5 / 0.30 / false | Tossing |

The policy file still holds values of the older lock-on flow (most of `lockon.*`, `approach.turns_rad`, `pick.align.*`, `pick.realign_*`, `search.max_tries`, …). They are read and checked, but the code no longer uses them.

Other config files: arm poses `artifacts/srf_recycling_ws/configs/poses/manipulator.json`, model and server choices `artifacts/srf_recycling_ws/configs/ml/model.json`, aiming and VLA joint offsets `artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json`, detection filtering and gripper masks `artifacts/srf_recycling_ws/configs/detector/`.

[Previous: boundaries with the AI servers](03-ai-responsibilities.md) · [Next: communication and cancel](05-communication-and-cancel.md)
