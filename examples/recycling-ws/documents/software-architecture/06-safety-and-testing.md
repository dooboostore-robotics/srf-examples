English · [한국어](06-safety-and-testing_KO.md)

# 06. Safety, failure and testing

[Architecture contents](README.md)

## Goal

So that wrong AI answers, map markers or detections never get the robot hurt or sent somewhere wrong, the code checks things itself **before and during motion**. The model is not a safety device.

## Safety checks in the code

### Arm

- Every MoveIt goal joint is clipped to limits — joint1~3 ±180°, joint4 (wrist) −1.79 ~ 2.04 rad (beyond that the gripper hits the forearm) (`mission_policy.hpp`, `mission_manager_node.cpp`).
- The gripper range is −10 ~ 17.5 mm. At 19 mm it hit the end stop and held at 0.3–0.4 A until it overloaded (`mission_policy.hpp`, `vla_pilot_node.cpp`).
- Before a pick, the kinematics must reach both the grasp point and the point above it; if not, the arm does not move (`skills/approach.cpp` · `skills/pick.cpp`).
- It waits out the mux handover time between arm motions — so the start of a trajectory is not swallowed and the arm does not jerk.
- When the engine starts or the OpenCR restarts, the arm is folded.

### Wheels

- VLA action velocities are clipped to 0.15 m/s and 1.0 rad/s (within twice the training data) (`vla_pilot_node.cpp`). The engine's velocity_smoother clips every command again to 0.26 m/s and 1.0 rad/s (`engine/engine.cpp`).
- `collision_monitor` blocks Nav2 and teleop commands but does not watch `cmd_vel_recycle` (deliberate approach steps). Instead the mission stops on its own using the lidar: 0.17 m in front of a bin; it does not turn on the spot to look around with something within 0.26 m; when backing off it watches the rear lidar (`back_out`).
- Drive monitoring: stalled for 20 s, or spinning more than one full turn within 30 cm → give up that goal (`mission_manager_node.cpp`).

### Objects

- The grasp is re-checked at every step while carrying and right before releasing.
- If the release fingertip is outside the bin box, it does not count as success.
- If placing fails while the object is still held, it tries twice more without putting it down.

### Stop by a person (E-STOP)

- The E-STOP button in the web Manipulator tab calls `arm/stop`. The robot cancels the MoveIt trajectory, ends the mission and every skill (the mission's Nav2 goal and `vla_pick` are cancelled, the wheels stop), and holds the arm where it is (`robot_status_node.cpp`, `mission_manager_node.cpp`, `vla_pilot_node.cpp`).
- Nothing starts again by itself. A person must start the mission again.
- It does not stop a Nav2 goal sent from the viz: that one must be cancelled in the viz.
- **This web page does not check the answer**: it shows "E-STOP: 현재 자세 유지" ("holding the current pose") even when the robot is disconnected, so the robot must be watched (`viz/web/www/plugins/manipulator.js`). The `manipulator` panels of srf-manipulation (web · Qt) show in red "멈췄는지 확인 못 했다" ("could not confirm the stop") when there is no answer.

### Time limits

| What | Limit |
|---|---|
| one VLA pick | 40 s (`pick.vla.timeout_s`); ends after 3 consecutive server failures |
| detection request | 5 s (`ObjectDetectorNode::Options.detect_timeout`) |
| re-checking the floor after a pick | 3 s (`pick.floor_check_s`) |

### Limits (what the code does not do)

- It does not replace a hardware emergency stop or motor driver protection.
- `cmd_vel_recycle` steps are outside collision monitoring — for low objects the lidar (13 cm above the floor) cannot see, the mission's lidar check does not help either.
- It does not know whether a bin is full (it only knows bins from map markers).

## Reading failure results

| `state` | Meaning |
|---|---|
| `done` | the skill's end condition was met (recycling: all three types placed, or all search spots used — see `missing`) |
| `failed` | reason in `error` (e.g. "… 회수통 approach 마커가 없다" ("… no bin approach marker"), "팔: MoveIt 실패" ("arm: MoveIt failed")) |
| `stopped` | stop · new command · action cancel |
| `rejected` | another skill is using the same resources (reason under `rejected` in `skills/status`) |

Failing to pick or place one object during recycling is not a mission failure — that object is skipped and the mission continues ([04](04-sorting-mission.md#5-retries-and-finish)).

## Tests

```bash
cd examples/recycling-ws
./run-tests.sh     # builds with build.sh tests, then runs srf_engine_tests · srf_simulator_tests · srf_bag_tests · srf_recycling_ws_tests in order
```

Files in `srf_recycling_ws_tests` (`CMakeLists.txt`):

| File | Tests | What they check |
|---|---|---|
| `tests/test_mission_manager.cpp` | `mission_parse_command` · `mission_search_route_and_seen` · `mission_front_point_and_object_at` · `mission_front_extent` · `mission_aim_joints_gripper_faces_object` · `mission_parse_seen` · `mission_visual_servo_step` · `mission_drive_track_joint1` · `mission_grasp_height_and_wrist_order` | command parsing, search route and target selection, lidar front point, arm aiming and image servo geometry, drive tracking joint1, grasp height and wrist angles |
| `tests/test_mission_policy.cpp` | `mission_policy_schema_matches_code` · `mission_policy_default_file_clean` · `mission_policy_extends_and_errors` | schema defaults = code defaults, no warnings in default.yaml, extends · overrides · cycles · invalid values |
| `tests/test_skills.cpp` | `skills_resource_reject_and_states` · `skills_continuous_stop` · `skills_arm_poses_file` · `skills_goto_goal_and_conflicts` · `skills_look_around_new_markers` | rejection on resource overlap, stopping continuous skills, `manipulator.json` poses, go-to goals, new markers from look-around |
| `tests/test_nav_cell_planner.cpp` | `nav_cell_route_goes_and_comes_back_through_gates` | round trip on cell/gate routes |
| `tests/test_vla_pilot.cpp` | `vla_reply_parse` · `vla_request_parts` · `server_base_url` · `vla_front_window` | VLA response parsing, multipart request, server address, front lidar window |

These are function-level tests. The full mission flow (driving, approaching, picking, placing) is tested in the simulator with the window on and watched together, with numbers checked against simulator ground truth and logs — passing in the simulator does not count as success on the real robot.

[Previous: communication and cancel](05-communication-and-cancel.md) · [Architecture contents](README.md)
