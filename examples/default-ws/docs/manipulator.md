English · [한국어](manipulator_KO.md)

# Manipulator: pick / place / on-body

Deterministic pick and place. It does not use a learned model (see [vla.md](vla.md) for that).
Arm control is done by [srf-manipulation](../../../libs/srf-manipulation/README.md).

## 1. Sources

| File | Role |
|---|---|
| `engine/nodes/pick_place/pick_place_node.cpp` | nav2 approach, MoveIt sequence, gripper, floor/body place |
| `engine/nodes/llm_input/llm_input_node.cpp` | pick/place intent → `pick/command` |
| `engine/nodes/grasp_detector/grasp_detector_node.cpp` | Real robot: find objects in the D435 → `sim_graspable`, `grasp_info` |
| `simulator/main.cpp` | Simulator: publishes `sim_graspable`, serves `sim/deck_free` |
| `simulator/robots/waffle_pi_arm.hpp` | Simulator robot (inherits `srf_simulator::robots::ArmRobot`) |
| `configs/simulator/worlds/maze.yaml` | World: the yellow puck (`yellow_puck`) |
| `../../../libs/srf-simulator/src/robots/arm.cpp` | Simulator grip check (finger contact), deck contact |
| `../../../libs/srf-manipulation/src/arm_chain.cpp` | IK failure messages |

## 2. Gripper and objects

| Item | Value |
|---|---|
| Max gripper opening | About 6.2 cm (finger gap 2.44 cm + 2×1.9 cm) |
| Open command | `grip = 0.019` m |
| Close command (4 cm puck) | `grip = 0.008` m (`kPuckGrip`; 0 closes too far) |
| Close command (when the width is known) | `clamp((width − 0.002 − 0.0244) / 2, 0.006, 0.0175)` (when width > 0.030 m) |
| Max object width | pick is refused if the object is wider than 0.072 m |

The world `configs/simulator/worlds/maze.yaml` has a yellow puck: radius 0.02, height 0.12, at `(0.28, 0)`.

```yaml
yellow_puck: {extends: package://srf_simulator/objects/puck.yaml, color: [0.95, 0.85, 0.15], radius: 0.02, height: 0.12, mass: 0.03, friction: 0.5, pose: {x: 0.28}}
```

The default `puck.yaml` puck is 12 cm across. That is wider than the 6.2 cm opening, so two fingers cannot reach it. This follows from the code. It was not checked on a robot or in the simulator.

The simulator publishes `sim_graspable` every 250 ms (4 Hz). The current code sends the position of the puck named `puck_3`, not `yellow_puck` (`simulator/main.cpp:340`). See [Open issue](#9-debugging).

```cpp
if (const auto* object = world->find("puck_3") /* yellow puck */; object != nullptr) {
  pose.pose.position = {object->pose.x, object->pose.y,
                        object->z + object->height / 2.0};
}
```

## 3. Pick flow

`llm_input` → `pick/command` → `PickPlaceNode::worker_loop` → `pick()`.

1. `approach()`:
   - Object more than 0.80 m away → `navigate_to_puck()`: sends a nav2 `NavigateToPose` goal to a point 0.34 m in front of the puck. Needs a map and localization. The failure message is `nav2 접근 실패 (지도/SLAM 확인)`.
   - Otherwise, local forward and turn motion. It stops 0.25 m in front of the arm base. If the distance does not shrink for 3 s, it fails with `approach stalled`. After 20 s it fails with `approach timeout`.
2. Convert the object position to `base_link`.
3. Workspace check: `0.12 < x < 0.40`, `|y| < 0.22`. Outside this, the pick fails.
4. `move_to()` (MoveIt, joint space, `goal.cartesian = false`):
   - `approach`: `x, y, center + 0.07`, pitch 35°, grip 0.019
   - `descend`: `x, y, center + 0.015`, pitch 45°, grip 0.019
   - `close`: same pose, grip = close value
   - `lift`: `x, y, center + 0.12`, pitch 20°, grip = close value
5. `move_to()` does not only check the action state. If `MoveGroupResult.error_code` is not `NONE`, it fails. It waits up to 45 s for the result.
   On a `controller` error, it starts the controller again and sends the goal once more.

## 4. Place flow

`place` is chosen by `target`. It is not a separate intent.

| target | Meaning | Sequence |
|---|---|---|
| `floor` (default) | Put on the floor | `lower` z=0.06, pitch 45° → `open` → `retreat` z=0.24, pitch 20° |
| `body` | Put on the robot deck | `body_approach` z=0.26 → `body_lower` z=0.17 → `body_open` → `body_retreat` z=0.26 |

- If IK fails for `lower`, it tries once more at z=0.07, pitch 35°.
- For `body`, the `(x, y)` comes from the empty spot that `sim/deck_free` returns. If the service fails, it uses `(0.05, 0)`.
  If that spot fails, it tries `(0.05, 0)` once more (`body_retry`).
- `(0.05, 0)` is 14 cm from the arm base (x = −0.092). `(−0.03, 0)` (6 cm) was outside the minimum IK reach (older measurement).
- Voice mapping: `내려놔/바닥/다시 내려놔` → floor. `내 몸/몸 위/상판` → body.

## 5. pick/status stages

`pick/status` is a JSON string. The stage names are:

```text
pick:   executing → approach | navigating → descend → close → lift → done
place:  executing → body_approach → body_lower → body_open → body_retreat → done
        executing → lower → open → retreat → done
failure: stage "error", with the reason in the "error" field
```

`approach` and `navigating` are sent once each. Progress from `move_to` (`progress`, `state`) is sent on the same topic.

## 6. Simulator: grip and deck

The simulated arm runs in MuJoCo physics. An object is held because the fingers touch it. It is not attached in code.

- **Held (`held`)**: both finger bodies touch the same object → `held = true` (`arm.cpp:227-231`).
- **On deck (`on_robot`)**: not held, touches the trunk (`base_link`), and z > 0.08 → `on_robot = true` (`arm.cpp:232`). It moves with the robot.
- Held and on-robot objects are left out of collision resolution (`srf_simulator/src/world.cpp`).
- The grip check only looks at `graspable` objects. Currently every non-static object is set to `graspable` (`solid.cpp:176`).

### Empty spot on the deck (`sim/deck_free`)

The D435 is lower than the deck and in front of it, so it cannot see the deck. The empty spot is computed from the robot model and object positions (`simulator/main.cpp:72-100`). The computation runs in the simulation loop. The service only returns the stored value.

```text
Candidates: x = 0.05 … −0.05 (step 0.01), y = 0, ±0.04, ±0.08, ±0.10
Excluded:   within 0.125 m of the arm base (0.09 + puck radius 0.02 + margin 0.015) or beyond 0.32 m
            near the LDS box (within 0.069 m)
            overlapping an object on the deck (z ≥ 0.08)
Chosen:     the first free spot (starting at x = 0.05, y = 0)
```

## 7. Showing the arm in the simulated D435

The simulated D435 draws the robot URDF mesh (`../../../libs/realsense-srf/simulator/src/hardware/simulated_realsense_hardware.cpp:94-116`). The arm and gripper appear in color and depth. The VLA/VLM need this to see the arm state through the camera.

## 8. Real-robot object detection (grasp detector)

In simulation, `sim_graspable` comes straight from the world. On the real robot, `GraspDetectorNode` finds objects in the D435 color and depth images and publishes the same topic.

```text
camera/color/image_raw ─┐
camera/depth/...       ─┼→ HSV red / yellow / blue masks → largest contour (area ≥ 120 px)
                        │   nearest depth cluster → 3D point
                        │   camera_color_optical_frame → odom (TF)
                        ▼
                sim_graspable (Path, odom)
                grasp_info   (String JSON: color, width, height, depth, x, y, z)
```

- `SRF_DEFAULT_WS_GRASP_DETECTOR` defaults to `1` (`real/main.cpp`). Set it to `0` to turn detection off.
- Without OpenCV the node still builds, but detection is off (`grasp_detector_node.cpp`: `실기 물체 검출 비활성`).
- `grasp_info` and `sim_graspable` also show up in the web Topics view.
- On the real robot, local approach drives forward to 0.25 m.

## 9. Debugging

- Read `pick/status` in the `action` line of the AI panel.
- `IK 도달 불가 (pos err ...)` → the target is outside the workspace or below the minimum reach (`arm_chain.cpp`). For body, `x = 0.05`; for pick, `x ≈ 0.28` (older measurements).
- If the arm does not move, check `MoveGroupResult.error_code`, and whether something with a higher priority in `joint_state_mux` is holding the arm.
- **Open issue**: the simulator's `sim_graspable` sends `puck_3` (at `(−1.987, 1.414)`), not the yellow puck `yellow_puck` (at `(0.28, 0)`). It is not decided which puck should be sent.

## 10. Examples (the 20 commands are in commands.md)

All 20 manipulator commands are in [commands.md](commands.md#1-manipulator-20).

```text
"앞에 있는 노란색 퍽을 집어 올려"
  → intent=pick, target=yellow
  → more than 0.80 m away: nav2 (0.34 m in front of the puck); otherwise local approach (stops at 0.25 m)
  → approach → descend → close → lift
  → pick/status done, holding_ = true

"바닥에 내려놔" / "다시 내려놔"
  → intent=place, target=floor
  → lower z=0.06 → open → retreat

"잡은 물건을 내 몸에 올려놔"
  → intent=place, target=body
  → pick an empty (x, y) with sim/deck_free
  → body_lower z=0.17 → open → retreat
  → simulator: the on_robot object moves with the robot
```
