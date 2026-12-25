English · [한국어](mission_KO.md)

# Mission spec — sorting recyclables (as of the current code)

> This document records **only what has been confirmed in the source code**. When the code changes, update this document with it.
> Structure and node descriptions: [software-architecture/README.md](software-architecture/README.md)

## 1. Goal (one sentence)

The robot drives around a closed maze arena, finds and picks **one can, one PET bottle and one paper item** (one of each type), puts each in the bin for its type, and returns to its starting spot.

- "One of each type": once a type has been placed, the robot stops looking for it. The mission ends when all three types are in, or when every search spot has been used (`engine/nodes/mission/skills/recycle.cpp`).
- Robot: TurtleBot3 Waffle Pi + OpenMANIPULATOR-X (4-axis arm + gripper) + wrist RealSense D435 (color and depth). The **wrist RealSense is the only camera** used for mission decisions.

## 2. Arena and map markers

The arena is defined by one map (`artifacts/srf_recycling_ws/maps/recycling_facility/markers.yaml`; the currently selected map is `artifacts/srf_recycling_ws/maps/map.json`) and the markers on it. The robot **does not look for bins with the camera** — it knows where the bins are from map markers.

| Marker | Meaning | Where the mission uses it |
|---|---|---|
| zones `kind: cell` · `gate` | maze cells and the passages between them, if the map has them | cell routes drawn and sent from viz (`engine/nodes/nav/nav_cell_planner_node.cpp`); the mission does not need them |
| `search_11` · `search_12` · `search_13` (`kind: search`) | the spots the mission visits, in this order. The map may hold other `search_N` markers; the mission does not go there | `skills/recycle.cpp` |
| zone `kind: bin` + `category` (can · pet · paper) | bin box (position, size, height) | where to place · "placed inside the bin?" check (`mission_manager_node.cpp`) |
| `bin_30/31/32_approach` (`role: bin_approach`, `category`) | standing spot in front of a bin | goal when going to place (`mission_manager_node.cpp`) |
| `robot_home` (`role: start`) | start and return spot | where it returns at the end |

Objects are put onto the map by `object_detector`, a program on the PC, as **volatile markers** (`owner=object_detector`, `kind=dynamic`). The mission picks its targets from `shape_<number>` — an object standing on the floor, found by depth, with the type the detector voted for in `class`. `item_<type>_<number>` and `box_<number>` are tracks of the detections themselves ([doc 03](software-architecture/03-ai-responsibilities.md#two-kinds-of-map-markers)).

## 3. Commands

A command is a single goal string for action `recycle`: a sentence or a JSON skill (`mission_manager_node.cpp`).

| Command | What it does |
|---|---|
| `분리수거해` ("sort the recycling", or `recycle`) | the full mission in this document |
| `중지하고 처음위치로` ("stop and go home"; also matches `처음`+`위치/자리`, `원위치`, `복귀`, `home`) | stops what it is doing, goes to `robot_home` and folds the arm |
| `{"skill": name, …}` | a single skill (pick · place · move · pose …) — [doc 04](software-architecture/04-sorting-mission.md#skill-list) |
| service `recycle/stop` | stops all skills (the robot stays where it is) |

Arguments that can be appended to a command sentence (`mission_manager_node.cpp`):

- `policy=name` — policy file `artifacts/srf_recycling_ws/configs/policy/mission/<name>.yaml` (if absent, the `SRF_MISSION_POLICY` environment variable; default `default`)
- `vla=on|off` — whether to hand grasping to the VLA server
- `planner=claude|script` — read and shown, but the pick code no longer asks the AI server
- `fallback=on|off` — whether to fall back to a scripted pick when VLA fails to grasp

## 4. Mission flow

```mermaid
flowchart TD
  S[분리수거해] --> L[detection on · turn once on the spot · look]
  L --> K{shape marker of a wanted type?}
  K -->|yes, nearest| C[drive to it → measure by depth → type check]
  K -->|no| R[next spot: search_11 → 12 → 13]
  R --> L
  C -->|cannot reach, 2 times| F[skip this object] --> K
  C --> P[pick: script or VLA]
  P -->|no grasp, 3 times| F
  P -->|holding| B[to the bin: toss, or stop 17 cm in front and release above it]
  B -->|dropped or outside| K
  B -->|inside bin| X{all three types placed?}
  X -->|no| K
  X -->|yes| H[robot_home → fold arm → done]
  R -->|no spot left| H
```

Phase names are published as `phase` on `recycle/status`: `탐색 지점` (to a search spot) → `둘러보기` (turn around) → `보기` (look) → `다가가기` (approach) → `줍기` (pick up) → `넣기` (put in) → `bin 이동` (to bin) → `던지기` (toss) or `bin 접근` (bin approach) → `place`. The buzzer also sounds on the main phases (`buzzer/play`).

### Why it works this way

- **It stands still to look**: at every spot it turns once on the spot. The 3D reconstruction only reports objects within about 0.8 m, and it remembers what it has seen — looking only in the driving direction missed objects right beside the robot.
- **Only markers with a type**: on the real robot the reconstruction also reports bits of floor and wall as shapes; without a type from the detector they are not touched.
- **Map from afar, depth up close**: a marker is good for driving there; right before grasping, one fresh depth image is more accurate.
- **Bins come from the map**: bin positions do not change, so there is no need to find them again with the camera.

## 5. Success, failure and skipping

| Judgement | Criterion (code) |
|---|---|
| Holding | gripper current ≥ `pick.hold_current_a` (0.30 A). Without a current reading, a gripper that did not fully close means holding |
| Placed (one success) | set in: at release, the fingertip (map) is within the bin zone box + 1 cm (`deliver.inside_margin_m`). Tossed: no new marker in front of the bin within 4 s |
| Dropped while carrying | an empty hand for more than 1 s while driving → the arm sweeps the chassis, and the nearest marker is chosen again |
| Mission `done` | all three types placed, **or all search spots used**. `placed` and `missing` in the result tell which |
| Mission `failed` | a missing arm pose and other errors before it starts moving |
| Mission `stopped` | `recycle/stop` · new command · action cancel |

**There is no separate "hold" decision.** The mission does not stop in a "hold" state when unsure; it skips that one object and looks for another. What is skipped is remembered by place (12 cm around it) until the mission ends: boxes, types already placed, and objects that failed too often.

## 6. Retries

| What | How |
|---|---|
| Cannot get to the object, or cannot grasp from there | the arm straightens the object once and it measures again; after 2 failures the object is skipped |
| Type unknown · pick failed | up to 3 times, then skipped |
| VLA pick | 3 times (`pick.vla.attempts`); if it still cannot grasp and `pick.vla.fallback` is set, scripted pick |
| Place failed, still holding | two more tries without putting it down |
| Stuck on the route | when Nav2 reports it is stuck, back off and re-route (2 times, `drive.stuck_retries`). If it moves less than 5 cm in 20 s or spins more than one full turn within 30 cm, give up that goal |
| Cannot reach a search spot | go to the next one |

## 7. Policy (numbers live outside the code)

Decision thresholds, timings, speeds, distances and feature toggles are in a YAML policy. **It is reloaded on every recycling command**, so editing the file is enough — no rebuild (`engine/nodes/mission/mission_policy.hpp`).

- `artifacts/srf_recycling_ws/configs/policy/mission/schema.yaml` — fields, types, defaults, ranges
- `default.yaml` — all values · `vla.yaml` (extends default, VLA picking on) · `vla-local.yaml` (extends vla, server 127.0.0.1)
- For the pick method, `planner.mode` (script · vla) in `artifacts/srf_recycling_ws/configs/ml/model.json`, chosen in the viz VLA panel, overrides the policy, and command arguments override that (`mission_manager_node.cpp`)

Key values are in [doc 04](software-architecture/04-sorting-mission.md#key-parameters).

## 8. Simulator and tests

- The simulator uses the same engine and the same mission node. In the simulator, the detector can be made slow, lossy and confused like the real one (`object-detector/object_detector_node.cpp`, `min_latency` · `item_drop_rate` · `item_flip_rate`).
- Unit tests: `./run-tests.sh` — list in [doc 06](software-architecture/06-safety-and-testing.md#tests).
