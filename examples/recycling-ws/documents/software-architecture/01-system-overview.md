English · [한국어](01-system-overview_KO.md)

# 01. System layout and roles

[Architecture contents](README.md)

## Goal

Split "mission decisions", "finding the way" and "driving the arm with VLA" into separate nodes of one engine process, run "seeing objects" as its own program on the PC, and keep the heavy neural networks in HTTP servers. Each node only needs to know its own job, and the servers can run anywhere there is a GPU.

## Node map

```text
engine (engine/engine.cpp — on the robot for real hardware, on the PC for the simulator; same engine)
├─ mission_manager      the recycling mission and all skills (decisions · ordering · retries · success judgement)
├─ vla_pilot            action vla_pick — sends the VLA server's action chunks to the wheels and arm       [when enable_camera]
├─ depth_processor      wrist depth cleaned up → camera/depth/image_rect_raw/process                      [when enable_camera]
├─ nav_cell_planner     cell/gate route services (nav_cell/*) — called by viz                              [when enable_nav2]
└─ (SRF base nodes) bt_navigator · planner/controller · costmap · map_marker · move_group (MoveIt)
                   · twist_mux · velocity_smoother · collision_monitor · joint_state_mux · arm_servo …

object-detector (object-detector/main.cpp — a program on the PC, ./run-object-detector.sh)
├─ object_detector             wrist RealSense image → detection server → types and object markers
└─ point_cloud_reconstruction  depth images → 3D surface and the objects standing on the floor

HTTP servers on the PC
├─ tools/detect_server.py         :8768  POST /detect/<model>  object and box bboxes (+ OBB angle · contour) + AprilTag
├─ tools/vla_server.py            :8766  POST /act/<run>/<step>  SmolVLA action chunks
└─ tools/cloude/cloude_ai_server.py :8769  POST /<provider>/vla  grasp point and joint sequence via Claude · OpenCode
```

The engine does not call the AI plan server today; it is started and tried by hand ([03](03-ai-responsibilities.md#ai-plan-server-claude--opencode)).

Sources: node creation `engine/engine.cpp` (engine) · `object-detector/main.cpp` (PC). Default server addresses: `object-detector/object_detector_node.hpp` (`127.0.0.1:8768/detect`), `mission_policy.hpp` (VLA `pa200.local:8766/act`). The server and model chosen in viz are saved in `artifacts/srf_recycling_ws/configs/ml/model.json` and survive restarts (`engine/nodes/model_config.hpp`).

## Who owns what

| Component | Owns | Does not own |
|---|---|---|
| `mission_manager` (`engine/nodes/mission/`) | receiving commands, skill resource management, target selection, drive monitoring, approaching, picking (script), grasp check, placing and success judgement, retries, status reporting | image neural networks, path planning algorithms, joint trajectory planning |
| `object_detector` (`object-detector/`, on the PC) | sending images (up to 12 frames stacked), filtering out the gripper, arm and small boxes, 3D position, long axis and standing/lying from depth, adding and removing the map markers of objects and boxes, writing the type on `shape_*` markers | choosing which object to pick |
| `vla_pilot` (`engine/nodes/vla/`) | sending observations to the VLA server and issuing action chunks to the wheels and arm at 10 Hz, applying joint offsets, measuring server health (`/health`) | grasp and success judgement (the mission does that) |
| `nav_cell_planner` (`engine/nodes/nav/`) | shortest path on the cell/gate graph (Dijkstra) → waypoints, for viz. The mission no longer uses it: it sends Nav2 goals of its own | obstacle avoidance (the Nav2 costmap does that) |
| Nav2 (`bt_navigator` …) | driving along waypoints, avoiding boxes and people with the costmap obstacle layer | choosing goals |
| MoveIt (`move_group`) | trajectories to arm joint goals and fingertip goals | where to pick |
| Detection server | bbox, type, angle, contour, tags | 3D and tracking (`object_detector` does that) |
| VLA server | image + state → 50-step action `[v, w, j1~4, grip, done]` | when to stop (vla_pilot and the mission cut it off) |
| AI plan server | image + state → object box, standing/lying, small body adjustments, joint sequence | execution (nothing in the engine calls it now) |

## Keeping wheel and arm commands from mixing

Several nodes drive the same wheels and arm, so there are priority muxes.

- Wheels: `twist_mux` — teleop 100 > `cmd_vel_recycle` 50 (mission, vla_pilot) > `cmd_vel_nav` 10 (Nav2) (`engine/engine.cpp`). When the mission closes in on a bin or an object, it briefly overrides Nav2 from above instead of cancelling it.
- Arm: `joint_state_mux` — teleop 100 > mission 50 (`arm_joint_command_mission`: head motion while driving, vla_pilot) > servo 40 (`arm_servo/joint_target`: tracking) > MoveIt 10 (`engine.cpp`).
- `collision_monitor` does not watch `cmd_vel_recycle` — those are deliberate approach steps toward objects and bins and must not be blocked. Instead the mission stops on its own using the lidar (`engine.cpp`).

## Where things run

- Engine (all nodes): on the robot (Pi) for real hardware, on the PC for the simulator.
- `object-detector`: always on a PC, for the robot and for the simulator.
- Servers: detection and VLA on the GPU PC (default `pa200`), the AI plan server on the PC. Launch scripts `run-detect-server.sh` · `run-vla-server.sh` · `tools/run-cloude.sh`.
- The `run-llm-server.sh` and `run-vlm-server.sh` (LLM, VLM server) scripts are in the repo, but **no current engine node calls these servers** ([03](03-ai-responsibilities.md#llm--vlm)).

[Next: lifecycle of one command →](02-command-lifecycle.md)
