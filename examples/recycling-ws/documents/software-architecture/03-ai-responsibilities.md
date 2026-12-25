English · [한국어](03-ai-responsibilities_KO.md)

# 03. Boundaries with the AI servers

[Architecture contents](README.md)

## Goal

Neural networks only do "image → answer"; our own code decides whether to trust that answer and how to use it. So swapping a model leaves the mission rules and safety checks unchanged, and a dead server does not make the robot move erratically.

| Server | Called by | When | Returns | What our code does |
|---|---|---|---|---|
| Detection `tools/detect_server.py` (:8768) | `object_detector` (the PC program) | every frame while detection is on, or while a shape marker is in view within 3 m | bbox · type · image angle · contour · AprilTag | filtering, 3D from depth, tracks and map markers |
| VLA `tools/vla_server.py` (:8766) | `vla_pilot` | during picking when `pick.vla.enabled` | 50-step action `[v, w, j1~4, grip, done]` | clip to limits and run at 10 Hz, re-query every 2 steps |
| AI plan `tools/cloude/cloude_ai_server.py` (:8769) | nothing in the engine today | by hand (curl) | object box · standing/lying · small body adjustments · joint sequence | — |

## Detection server → object markers

### What is sent and returned

- Once detection is on (`object_detector/set_watch` · `watch`), `object_detector` sends wrist RealSense color frames **up to 12 at a time** — the WiFi round trip is long, and one at a time only managed 3–5 frames per second (`object-detector/object_detector_node.hpp`).
- Request: `POST <server>/detect/<model>` multipart — `info` (encoding · width · height · `meta`: capture time and the TF set at that moment `base_link←camera`, `map←base_link`, `base_link←end_effector_link`) + raw image bytes (`object-detector/object_detector_node.cpp`). The server has no default model — the model name comes from `model.json detector.model` (currently `obb_40k`) or is chosen in viz (`object_detector/model`).
- Response: `objects: [{category, label, bbox(0~1000), angle?, angle_confidence?, polygon?, score…}]`, `tags`. Types are `can | pet | paper | bin | tag | obstacle` (`perception.hpp`). YOLO-OBB models give the long axis of the rotated box as `angle` (`tools/detector.py`). All fields from the server are carried in `seen`.

### What is filtered out (`object-detector/object_detector_node.cpp`)

1. **Gripper mask** — the robot's own gripper as seen by the wrist camera. If the measured polygon closest to the current gripper opening (`artifacts/srf_recycling_ws/configs/detector/<real|sim>_realsense_gripper_ignore_mask.json`) covers more than 60 % of the box (or contour, if there is one), the detection is dropped (`gripper_mask.hpp`, `detect_ignore.hpp`).
2. **Per-class filtering** — `artifacts/srf_recycling_ws/configs/detector/<real|sim>_realsense_ignore.json`: boxes that are too small or too large, disabled classes (`detect_ignore.hpp`).
3. **Own arm** — the arm links are projected onto the image via TF; if that line enters a box at more than 2 points, that box detection is dropped (items are kept, since the arm is reaching for them).
4. Before promoting to a marker, these are excluded: anything on top of the robot body · items within 10 cm of the fingertips · items within 20 cm of a box (a box corner misread as an item) · anything inside a map wall or more than 25 cm outside a cell · **items inside a bin zone** (already delivered). If the size measured from depth exceeds 16 cm, it is treated as a box rather than an item.

`bin` and `tag` detections are not turned into markers. Bins are known only from map markers.

### Measuring position from depth (`perception.hpp`)

`locate_shape(frame, bbox, radius)` — takes the **blob rising above the floor** from the depth inside the bbox and returns its center (base_link), the long-axis direction on the floor (`axis_yaw`), elongation (`elongation`) and footprint size. Color and depth frames are paired by closest timestamp, and the depth sensor (left IR) pose is used separately. For items, a 3.3 cm radius is added from the visible surface to reach the center (`object-detector/object_detector_node.cpp`).

- Standing or lying: if the blob's top is above 8 cm it is `standing`, otherwise `lying` (`object-detector/object_detector_node.cpp`).
- Long axis of a lying object: if the blob is elongated (1.6 or more), that axis; otherwise the detection angle (`angle_confidence ≥ 0.5`) projected onto the floor at the object's height.

### Two kinds of map markers

**Shape markers `shape_<number>` are what the recycling mission picks from.** They come from depth alone: `point_cloud_reconstruction` (also in the PC program) finds what stands on the floor, and `object_detector` gives each object a lasting number and puts it on the map with `pose` · `height` · `seen` · `views`. A marker disappears 3 s after the last update. Detections near a shape marker are counted as votes, and the type with the most votes is written on it as `class` — the mission only takes markers whose `class` is still wanted.

**Tracks `item_*` · `box_*`** come from the detection server (`object_marks.hpp`):

- Same object: if seen again within 15 cm (items) or 25 cm (boxes), the positions are averaged. Items are treated as the same object even when their types differ, and the most frequently seen type wins (can/PET confusion).
- States: `tentative` (candidate) → `confirmed` once detected twice within the first 10 frames → `coasting` when missing from the current frame.
- Removal: if the spot where it should be visible (in frame, in range, not hidden by the gripper) shows only floor in depth for 3 frames and over 0.7 s, or, when depth is unusable, if it is not seen once for 1.5 s. A candidate not confirmed within 10 frames is removed as a false detection.
- Marker names `item_<type>_<number>` · `box_<number>`, attributes `category` · `seen` · `track` · `state` · `confidence` · `pose` · `length`. Named memory markers `memory_<name>` are never removed automatically (`object_detector/remember` · `forget`).

## VLA server ↔ vla_pilot

**When it is used**: when `pick.vla.enabled` is on, and **only for the grasp itself**. The skills before it (approach, fine approach) bring the robot to a spot where the arm can reach the object; only then does VLA take over (`skills/pick.cpp`). Handing over from the start made it grasp at empty floor or thin air.

Mission → `vla_pilot` (action `vla_pick`, `skills/pick.cpp`):

```json
{"task": "pick up the can", "url": "<model.json vla.url or pick.vla.url>",
 "target": [x, y, z], "execute_steps": 2, "hz": 10, "timeout_s": 40}
```

- `task` words: can → `can`, pet → `plastic bottle`, paper → `paper box`.
- `target` is not the map marker but **the object center (base_link) just measured in the depth image**.
- The arm is first put in the driving pose (cruise) with the gripper open.

`vla_pilot` → VLA server (`vla_pilot_node.cpp`):

- Request `POST <server>/act/<model.json vla.model>` multipart: `info {task, state, realsense{encoding,width,height}, depth{…}}` + RealSense color image + depth image.
- `state` has 9 values: 4 joints (minus joint offset) · gripper position · gripper current · target xyz.
- Response `{"actions": [[v, w, j1, j2, j3, j4, grip, done], …]}` (50 steps = 5 s at 10 Hz).
- Execution: one step at 10 Hz. `v` is clipped to ≤ 0.15 m/s and `w` to ≤ 1.0 rad/s and sent on `cmd_vel_recycle`; joints get the offset added and are clipped to limits, the gripper is clipped to −10 ~ 17.5 mm, and both go to `arm_joint_command_mission` (`vla_pilot_node.cpp`).
- **Re-query interval**: after using `execute_steps` (currently 2) steps of a chunk, it queries again with the current observation. While waiting it keeps executing the remaining steps, and when the new chunk arrives it switches over, skipping as many steps as have elapsed since the observation time. With 5 steps it looked again too late: it went down without closing, came back up and closed on air (`mission_policy.hpp`).
- End: action `done > 0.5` → ok, over 40 s → timeout, 3 consecutive server failures → server, no image for 3 s → camera, cancelled → cancel.

Mission-side judgement: while VLA runs, the gripper grasp is checked every 0.5 s, and **after 2 consecutive grasps VLA is cut off** and the hand is raised with the gripper held closed. Even if VLA reports `done`, it only counts as success once the grasp is confirmed. If it fails to grasp 3 times (`pick.vla.attempts`) and `fallback` is set, it falls back to a scripted pick. The skill `pick_vla` is VLA only: no fallback.

Joint offset: `vla_joint_offset_rad` in `artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json` — the zero-point difference between the training (sim) arm and the real arm. Reloaded on every pick. The real-robot value is currently 0.

## AI plan server (Claude · OpenCode)

**The engine does not call it today.** The old pick code that asked it for a grasp point is gone; `pick.planner.mode = claude` and `pick.planner.url` are still read and shown (`recycle/policies`, `vla_pilot/status`), but every pick is a script or VLA. The server remains for trying things by hand: [tools/cloude/README.md](../../tools/cloude/README.md).

## LLM · VLM

`run-llm-server.sh` · `run-vlm-server.sh` and `tools/llm_server.py` · `tools/vlm_server.py` exist, but **no code in the current mission, detection, navigation or VLA nodes calls an LLM or VLM server**. Command sentences are interpreted by rules (keyword matching, `parse_command`), and target selection and deferral are done by shape markers and mission rules, not a VLM. (The AI plan server also has `/llm` · `/vlm` routes; the engine calls none of its routes.)

[Previous: command lifecycle](02-command-lifecycle.md) · [Next: recycling mission](04-sorting-mission.md)
