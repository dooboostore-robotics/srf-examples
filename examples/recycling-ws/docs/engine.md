English · [한국어](engine_KO.md)

# Engine (engine/) — build · run · node layout

[Docs index](README.md) · mission flow: [mission.md](mission.md) · device setup: [setup.md](setup.md) · addresses: [network.md](network.md).

The engine is the C++ code that **assembles every node that drives one robot into a single process** (the `Engine` class in `engine/engine.cpp`).
The goal is "code that runs in the simulator runs unchanged on the real robot". So the real-robot binary (`srf_recycling_ws_real`) and the simulator (`srf_recycling_ws_simulator`) use **the same `Engine`**; only the device implementations plugged in (OpenCR · lidar · camera) differ.
Nodes, topics, services and actions come from SRF (`../../libs/srf-engine`), our own robotics framework that implements the same concepts as ROS 2 without ROS.

---

## 1. At a glance

```mermaid
flowchart TB
  subgraph HW["Devices (real ↔ simulator swap)"]
    OCR["OpenCR<br/>wheels · arm · IMU · buzzer"]
    LDS["LDS-03 lidar"]
    RS["Wrist RealSense D435"]
  end
  subgraph IO["Sensor / Control layer"]
    SM["DeviceManager<br/>imu · scan · camera"]
    CM["DeviceManager (control) + controllers"]
  end
  subgraph EST["Localization · map"]
    EKF["ekf_filter_node"]
    CART["cartographer_node"]
    MAP["map_server · map_saver · map_marker · map_catalog"]
  end
  subgraph NAV["Navigation (Nav2 implementation)"]
    N2["costmap · planner · controller · behavior · bt_navigator · explore"]
    NC["nav_cell_planner"]
  end
  subgraph ARM["Arm"]
    MV["moveit_planner · moveit_executor · move_group"]
    SV["arm_servo"]
    JM["joint_state_mux"]
  end
  subgraph APP["Recycling"]
    MM["mission_manager"]
    VP["vla_pilot"]
  end
  OD["object-detector<br/>(PC program)"]
  SAFE["twist_mux → velocity_smoother → collision_monitor"]
  SRV["Detector server · VLA server (HTTP, separate processes)"]
  VIZ["viz (browser) — peer 9000"]

  OCR & LDS & RS --> SM
  CM <--> OCR
  SM --> EKF & CART & VP & MM
  RS -- "peer 9000" --> OD -- "seen · shapes · markers" --> MM
  EKF --> CART --> MAP
  MM & NC --> N2 --> SAFE --> CM
  MM --> MV --> JM --> CM
  MM --> SV --> JM
  MM --> VP
  OD & VP -. HTTP .-> SRV
  VIZ <--> MM
```

---

## 2. Build

`build.sh` is the single build entry point. `paths.sh` sets the paths — `build-mac/` (`../../libs/srf/build-mac`) on macOS, `build/` (`../../libs/srf/build`) on Linux (Pi · PC). macOS gets its own build folder because the repo's `build/` may hold a Linux (Docker) CMake cache.

| Command | Builds | Where |
|---|---|---|
| `./build.sh` | Pi: robot + `srf` command · PC/Mac: robot + `srf` command + simulator + viz-web | all |
| `./build.sh robot` | `srf_recycling_ws_real` (real-robot engine) | all |
| `./build.sh data-engine` | Same as `robot` — data collection uses the same binary with `--profile data-maker` | all |
| `./build.sh simulator` | `srf_recycling_ws_simulator` · `_object_detector` · `_cartographer` · `_slam_trial` · `_snapshot` · `_dataset` · `_vla_demos` · `_data_maker` | PC · Mac (needs Qt6) |
| `./build.sh data-maker` | `srf_recycling_ws_data_maker` only | PC · Mac (needs Qt6) |
| `./build.sh tests` | `srf_engine_tests` · `srf_simulator_tests` · `srf_bag_tests` · `srf_recycling_ws_tests` | all |
| `./build.sh viz-web` | `srf_recycling_ws_viz_web` | PC · Mac |
| `./build.sh tools` | `srf` command (`srf bag` · `srf topic`) | all |

- Environment variables: `SRF_RECYCLING_WS_JOBS` (parallel jobs, Pi default 2), `SRF_RECYCLING_WS_PULL=1` (`git pull --ff-only` before building), `SRF_RECYCLING_WS_REALSENSE_ROOT` (librealsense2 install location).
- With CMake 4.x, `build.sh` adds `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` (so old dependencies' `cmake_minimum_required` doesn't fail).
- `CMakeLists.txt` pulls in `../../libs/srf-engine` as a subproject to build `srf_engine::srf_engine`. **RealSense** is included only when both librealsense2 and libjpeg are found (`SRF_RECYCLING_WS_HAS_REALSENSE`). Otherwise it builds without the camera and the camera is off at run time (`real/run.cpp`).
- The **ROS 2 bridge** is optional: `--ros2` works only when built with `-DSRF_RECYCLING_WS_WITH_ROS2=ON`.
- Default paths are baked into the binary (`target_compile_definitions` in `CMakeLists.txt`): URDF · SRDF · the `artifacts/` root.
- Simulator and data-tool targets are not built on Linux ARM (Pi).

### Cross-build and deploy to the Pi (`tools/cross/`)

Building directly on the Pi (`pak`, Ubuntu 26.04 arm64) is slow, so we cross-compile in Docker on a PC (x86) and upload only the binary.

| Script | What it does |
|---|---|
| `tools/cross/build-pi.sh` | Runs `./build.sh robot && ./build.sh tools` inside a Docker image (`Dockerfile`, Ubuntu 26.04 + aarch64 toolchain `aarch64.cmake`) → `build-aarch64/srf_recycling_ws_real.stripped`. librealsense2 is fetched once from the Pi's `/usr/local` (source build) into `~/.cache/srf-cross/pi` |
| `tools/cross/deploy-pi.sh` | Copies the binary · `srf` · `configs/robots` · `artifacts/srf_recycling_ws/maps` (not overwritten if present) · `artifacts/srf_recycling_ws/configs` (not overwritten if the Pi's file is newer) and `run.sh` to `PI_HOST:PI_ROOT/examples/recycling-ws/` |
| `tools/cross/ship-pak.sh [ref]` | Checks out committed code (`origin/main` by default) separately → cross-build → deploy → restarts the Pi engine and waits for `ObjectDetector: ready` in the log. That node now runs on the PC, so the script ends with "엔진이 안 떴다" (engine did not come up) even when the engine is up — look at `artifacts/logs/engine.log` yourself |

- Defaults: `PI_HOST=pak`, `PI_ROOT=/home/pak/srf-robot`. The source is mounted at the `PI_ROOT` path inside the container, so the default paths baked into the binary are also correct on the Pi.
- The Pi's `run.sh` sets `SRF_RECYCLING_WS_ARTIFACTS_DIR` (`$PWD/artifacts`) and runs `./build/srf_recycling_ws_real --config artifacts/<App name>/configs/app.yaml "$@"`.

---

## 3. Running

### Real robot — `srf_recycling_ws_real`

`real/main.cpp` → `run_engine(argc, argv, "full")` (`real/run.cpp`). Sequence:

1. Read arguments and environment variables (argument > environment variable > default).
2. Create the `srf_engine::Context`: 10 executor threads, real clock (`SystemTimeSource`), peer network `0.0.0.0:9000`.
3. (Optional) Start the `--record` recorder and the `--ros2` bridge **before the nodes** — so latched topics published during construction (`map` · `tf_static`) are captured too.
4. Create the devices: `OpenCrHardware` · `Lds03Hardware` · `RealSenseHardware`.
5. Create the `Engine` and `start()` → until Ctrl+C (SIGINT/SIGTERM), call `log_status()` every 10 ms (prints SLAM · EKF status every 5 s).

| Argument | Environment variable | Default | Meaning |
|---|---|---|---|
| `--opencr PORT` | `OPENCR_PORT` | `/dev/opencr` | OpenCR serial |
| `--lidar PORT` | `LIDAR_PORT` | `/dev/tb3_lidar`, else `/dev/ttyUSB0` | LDS-03 serial (used only when the SLAM sensors include the lidar) |
| — | `SRF_RECYCLING_WS_SLAM_SENSORS` | `camera` | `camera` · `lidar` · `lidar+camera`. With `camera` the lidar node and the collision monitor are off |
| — | `SRF_RECYCLING_WS_SLAM_REMOTE=1` | off | cartographer runs on the PC (`./run-cartographer.sh`) instead of here |
| `--config APP_YAML` | — | none | App settings file (camera values, mesh paths). The Pi's `run.sh` passes it |
| `--urdf PATH` | — | baked in at build time | Robot model |
| — | `SRF_ROBOT_NAME` | `srf_recycling_ws` | App name = name of the folder under `artifacts/` |
| — | `SRF_VIZ_SERVER` | none | `host:9100` — the robot connects to that viz-web by itself |
| `--port N` | `SRF_RECYCLING_WS_SERVER_PORT` | 9000 | Peer port viz connects to (0 = off) |
| `--maps DIR` | `SRF_RECYCLING_WS_MAPS_DIR` | `artifacts/srf_recycling_ws/maps` | Map folder |
| `--map NAME` | — | Last map (`maps/map.json`) | Map to load at startup |
| `--slam` | — | off (`idle`) | Run cartographer in `mapping` |
| `--no-lidar` · `--no-camera` | `SRF_RECYCLING_WS_CAMERA=0` | on | Disable a device |
| `--profile full\|data-maker` | `SRF_RECYCLING_WS_PROFILE` | `full` | Node set (below) |
| `--disable` · `--enable` name,… | `SRF_RECYCLING_WS_DISABLE` · `_ENABLE` | — | Turn off/on any of `lidar camera slam map nav2 collision moveit arm status system_agent robot_state_publisher` (enable applies last) |
| `--scan-topic` · `--imu-topic` | `SRF_RECYCLING_WS_SCAN_TOPIC` · `_IMU_TOPIC` | `scan` · `imu` | Sensor topic names |
| `--scan-rate` · `--imu-rate` | — | 10 · 50 Hz | Sensor read rate |
| `--camera-width/height` | — | 640×360 | D435 depth stream |
| `--camera-color-width/height` | — | 640×360 | D435 color stream (detector input, 16:9) |
| `--camera-fps` | — | 30 | Shared by both streams |
| `--camera-rate` · `--camera-depth-rate` | `SRF_RECYCLING_WS_CAMERA_RATE` · `_DEPTH_RATE` | 60 · 30 Hz | New-frame poll rate · depth publish cap |
| `--camera-quality` · `--camera-color-decimation` · `--camera-depth-decimation` | — | 70 · 1 · 1 | JPEG quality · downscale factor |
| `--camera-serial` | `SRF_RECYCLING_WS_CAMERA_SERIAL` | first device | When several D435s are attached |
| `--executor-threads N` | `SRF_RECYCLING_WS_EXECUTOR_THREADS` | 10 | 0–64 |
| `--config APP_YAML`, `network` section | — | `security: false` in `configs/app.yaml` | Who may connect: `security` · `secret_key_file` · `clients` · `servers` ([srf-engine](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md#5-security)). **Security is off unless `security: true` is written: without it, or without that file, anyone on the same network can connect and send commands** |
| `--no-announce` | `SRF_RECYCLING_WS_ANNOUNCE=0` | announce | Don't announce the address on UDP 9099 (hidden from `srf discover`) |
| `--record PATH` | — | — | Record all topics to MCAP (`srf bag info/play`) |
| `--ros2` · `--ros2-namespace NS` | `SRF_RECYCLING_WS_ROS2` · `_ROS2_NAMESPACE` | off | ROS 2 bridge (ROS `/cmd_vel` arrives as `cmd_vel_teleop`) |
| — | `SRF_RECYCLING_WS_ARTIFACTS_DIR` | `artifacts/` baked in at build time | Root of the App folders (`<root>/<App name>/{configs,maps,schedule}`) |
| — | `SRF_RECYCLING_WS_CONFIG_DIR` · `_CALIBRATION_DIR` · `_POLICY_DIR` | inside the App folder | Single config locations |

An argument it does not know makes the engine print the usage and stop with exit code 2.

- Peer network: viz teleop sends on `cmd_vel`, but the robot receives it as `cmd_vel_teleop` (`receive_remap`). So large camera frames don't block commands on slow Wi-Fi, messages over 32 KiB are fragmented and the send buffer is 128 KiB (`real/run.cpp`).
- At startup the real robot **resumes the last map and pose** (`map_restore = map_and_pose`, file `artifacts/srf_recycling_ws/maps/map.json`). With `--slam` it does not.
- Stopping: `./stop-real.sh` on the Pi — sends SIGINT to `build/srf_recycling_ws_real` (and `_data_engine`), then SIGKILL if it hasn't exited within 5 s.

### data-maker profile

The minimal set for collecting training data. `--profile data-maker` turns off lidar · SLAM · map · Nav2 · collision monitor · MoveIt · resource monitor and keeps only wheels · arm · camera · robot status · TF (`real/run.cpp`). `data-maker/engines/engine-pi/main.cpp` is a binary (`srf_recycling_ws_data_engine`) that calls the same function with `data-maker` as the default profile.

### Simulator — `srf_recycling_ws_simulator`

`./run-simulator.sh` (run `./build.sh simulator` first). `simulator/main.cpp` takes the simulated devices of the driver repos (`SimulatedOpenCrHardware` · `SimulatedLdsHardware` · `SimulatedRealSenseHardware`) and plugs them into **the same `Engine`**. Only the engine-side differences from the real robot:

| | Real robot (`real/run.cpp`) | Simulator (`simulator/main.cpp`) |
|---|---|---|
| Clock | `SystemTimeSource` | `SimulatedTimeSource` (world steps advance time · speed multiplier) |
| Map restore | `map_and_pose` (map + pose) | `map` (pose from the start marker), default map `recycling_facility` |
| Config files | `real_*` | `sim_*` (gripper mask · detection filters · VLA offset) |

### Object detector — `srf_recycling_ws_object_detector` (PC)

`./run-object-detector.sh [--server HOST:PORT]`. It connects to the robot like a viewer (default `127.0.0.1:9000`, the simulator), rebuilds the scene in 3D from the depth images, asks the detection server for types, and puts the object markers on the map. **The recycling mission finds nothing without it.** It has its own window (`--headless` turns it off).

- For the real robot go through viz-web: `--server 127.0.0.1:9100`. Then the robot sends its images to the PC only once.
- The detection server is `--detect-url` or `SRF_RECYCLING_WS_DETECT_URL` (default `http://127.0.0.1:8768/detect`).
- With `--sim` the answers are made like the real robot's: 0.55 s late, 30 % of items dropped, 8 % swapped for another type.

---

## 4. Devices → Sensor / Control layer

Device classes handle **only the physical connection**; the Sensor layer publishes topics and the Control layer writes commands. That way swapping only the device implementation switches between real robot and simulator.

Each device and its nodes live in their own driver repo, pulled in as submodules next to `srf` (`../../libs/opencr-srf`, `../../libs/lds03-srf`, `../../libs/realsense-srf`; CMake targets `opencr_srf::opencr_srf`, `lds03_srf::lds03_srf`, `realsense_srf::realsense_srf` + `realsense_srf::hardware` when librealsense2 is found). Each driver also brings the simulated device with the same interface (its `simulator/` folder).

| Interface | Real implementation | Logical layer | What it does |
|---|---|---|---|
| `opencr_srf::OpenCrBaseHardware` | `OpenCrHardware` | `OpenCrControl` · `OpenCrImuSensor` (opencr-srf) · `robot_status` (here) | Wheel velocity · arm position commands, wheel · arm state, IMU, buzzer |
| `lds03_srf::LdsBaseHardware` | `Lds03Hardware` | `Lds03Sensor` | 360-beam `LaserScan` |
| `realsense_srf::RealSenseBaseHardware` | `RealSenseHardware` | `RealSenseSensor` | color (JPEG) · depth (16UC1 mm) |

### OpenCR (`OpenCrHardware`)

- USB serial at 115200, one-line ASCII protocol (firmware side: [opencr-srf/firmware/README.md](https://github.com/dooboostore-robotics/opencr-srf/blob/main/firmware/README.md)).
  - Sends: `C,<left>,<right>` (wheel rad/s, every 20 ms) · `A,<j1>,<j2>,<j3>,<j4>,<gripper m>` (blank = hold) · `AT,…` (arm torque) · `AR,…` (arm reboot) · `B,<Hz>,<ms>` (buzzer).
  - Receives: `S` (wheel position · velocity · current · temperature · battery) · `I` (IMU) · `M` (arm position · velocity · current · temperature) · `F` (arm errors) · `E` (wheel errors). Unknown lines are discarded.
- A reader thread opens the port asynchronously and reopens it every 1 s if it drops.
- `Twist` → wheel-velocity inverse kinematics (wheel radius 0.033 m · track 0.287 m, wheel limit 7.8 rad/s, left/right sign −1 — `real/run.cpp`).
- If no wheel command arrives for 0.5 s, it sends 0 (an extra check, separate from the firmware watchdog).
- The arm target is resent every 300 ms. When `A` lines stop, the firmware overwrites the target with "hold current pose"; the gravity-sagged pose then becomes the new target and the arm keeps sinking.
- When torque is turned on or off, any old arm command the controller was holding is discarded (`StaleArmCommand`) — enabling torque should lock the arm where it is, not snap it to an old pose.
- Gyro bias correction (`GyroBias`): when the wheels have been still for more than 0.5 s, it slowly tracks the gyro reading and subtracts it. If the value the firmware measured once at boot is wrong, the heading keeps drifting even while standing still.
- `OpenCrControl` exports state (`wheel_*/position·velocity`, `joint1~4 · gripper_*/position·velocity·effort`). Arm commands are NaN until the controller writes its first value, so **the arm doesn't snap to the zero pose at startup**. Arm commands go out every 50 ms; the wheel `C` line and the arm hold are both sent from one place, `tick()` at the end of `write`.

### LDS-03 (`Lds03Hardware`)

- 230400 baud, start command `AA 55 F0 0F`. The USB2LDS only sends data once DTR is lowered.
- Checks packet checksums and collects one revolution into 360 beams (range 0.05–12 m). Angle direction is reversed (`reverse`).
- Points that hit the robot body (inside the box x −0.21–0.075, y ±0.17 in base_link, lidar mounted at x = 0.060) are removed.
- Publish frame `base_scan`; no scan for more than 1 s counts as disconnected.

### RealSense D435 (`RealSenseHardware`)

- D435 mounted on the wrist (link5 bracket). Receives color RGB8 · depth Z16 via librealsense2. Runtime default for both is 640×360 @ 30 fps (`real/run.cpp`).
- A worker thread pre-encodes color to JPEG and depth to 16UC1 (mm); the Sensor layer just copies the latest (no encoding on consumer threads).
- The frame timestamp is the capture time — so images line up with the arm pose (TF) at that moment.
- `RealSenseSensor` publishes `camera/color/image_raw` (`camera_color_optical_frame`) · `camera/depth/image_rect_raw` (`camera_depth_optical_frame`) and posts status (`RealSense D435`) to `diagnostics` every 1 s.
- The depth → color alignment function `realsense_srf/align_depth.hpp` (realsense-srf) is used by `depth_processor` and the simulator tools.

### Pi camera

The front Pi camera only has a placeholder in the URDF (`pi_camera_link`). **The engine has no Pi camera driver or topic** (only the data tool `simulator/tools/dataset.cpp --sensor picam` uses it).

---

## 5. Node list

Names without parentheses are SRF node names. They are toggled by the `enable_*` fields of `EngineOptions` (`engine/engine.hpp`).

| Node | Source | Enabled by | What it does |
|---|---|---|---|
| (DeviceManager, sensors) | srf | always | Polls IMU 50 Hz · lidar 10 Hz · camera 60 Hz → `imu` · `scan` · `camera/*` |
| (DeviceManager, control) | srf | always | Device read/write 50 Hz + controllers 100 Hz |
| `joint_state_broadcaster` · `diff_drive_controller` (+ arm: `joint_trajectory_controller` · `arm_command_controller`) | srf | always | Nodes that join the control loop |
| `opencr` · `lds03` · `realsense` | driver repos | always · lidar in the SLAM sensors · `camera` | The devices: their sensors, controls and `diagnostics` |
| `depth_processor` | realsense-srf | `camera` | Wrist depth cleaned up → `camera/depth/image_rect_raw/process` |
| `robot_status` | `engine/nodes/status/` | `status` | OpenCR · lidar diagnostics, `arm_status`, arm torque · stop · reset, buzzer · melodies. Enables arm torque at startup (so the arm doesn't drop under gravity) |
| `diagnostics` | srf-system-agent | `system_agent` | This machine's CPU · RAM · GPU → `diagnostics` (1 s) |
| `robot_state_publisher` | srf-tf | `robot_state_publisher` | URDF → TF |
| `ekf_filter_node` | srf-localization | always | Wheel linear · angular velocity + IMU gyro → `odom → base_footprint` TF (50 Hz) |
| `cartographer_node` | srf-cartographer | `map` | Matches the wrist depth (or lidar) against the map: builds a map with `--slam`, otherwise localization only (`idle`) → `map → odom` TF |
| `map_server` · `map_saver` | srf-map | `map` | Read · write maps in `artifacts/srf_recycling_ws/maps/` |
| `map_marker` | srf-map | `map` | Map markers · zones (`markers.yaml`) |
| `map_catalog` | srf-map | `map` | Map list · switch · save, restore last map · pose |
| `global_costmap` · `local_costmap` | srf-nav (Nav2) | `nav2` | Static map · obstacles from the depth camera (or lidar) · keepout · inflation · speed zones / 1×1 m around the body |
| `planner_server` | srf-nav (Nav2) | `nav2` | NavFn · ThetaStar · Smac2D · SmacHybrid |
| `controller_server` | srf-nav (Nav2) | `nav2` | RegulatedPurePursuit → `cmd_vel_nav` (50 Hz) |
| `behavior_server` | srf-nav (Nav2) | `nav2` | Spin · back-up recovery → `cmd_vel_nav` |
| `bt_navigator` | srf-nav (Nav2) | `nav2` | `navigate_to_pose` · `navigate_through_poses`. Replans every 1 s, 3 recoveries |
| `explore` | srf-nav | `nav2` | Frontier exploration |
| `nav_cell_planner` | `engine/nodes/nav/` | `nav2` | Maze cells · gates → waypoints → `navigate_through_poses` |
| `moveit_planner` · `moveit_executor` · `move_group` | srf-manipulation (MoveIt) | `moveit` | Arm planning · execution (`move_action`) |
| `joint_state_mux` | srf-mux | `arm` | Picks the highest-priority arm joint command → `arm_joint_command` |
| `arm_servo` | srf-manipulation | `arm` | Smoothly follows a moving target within velocity · acceleration limits → mux (40) |
| `twist_mux` | srf-mux | always | Wheel command priority → `cmd_vel_mux` |
| `velocity_smoother` | srf-nav | always | Acceleration · velocity limits → `cmd_vel_smoothed` (`cmd_vel` if the collision monitor is off) |
| `collision_monitor` | srf-nav | `collision`, lidar in the SLAM sensors | Slow down · stop on lidar polygons in front → `cmd_vel` |
| `vla_pilot` | `engine/nodes/vla/` | `camera` | Action `vla_pick` — queries the VLA server and drives wheels · arm only when the mission calls it |
| `mission_manager` | `engine/nodes/mission/` | always | Recycling mission · skills (action `recycle`, viz recycling tab) — [mission.md](mission.md) |

---

## 6. Wheel command chain

Several sources want to drive the wheels, so **only one passes by priority**; it is then smoothed and filtered for collisions (`engine/engine.cpp`).

```mermaid
flowchart LR
  N["Nav2 controller · behavior<br/>(also mission_manager)<br/>cmd_vel_nav · priority 10 · 0.3 s"] --> M
  R["mission_manager · vla_pilot<br/>cmd_vel_recycle · priority 50 · 0.5 s"] --> M
  T["Human (viz · ROS 2)<br/>cmd_vel_teleop · priority 100 · 0.5 s"] --> M
  M["twist_mux<br/>→ cmd_vel_mux"] --> S["velocity_smoother<br/>0.26 m/s · 1.0 rad/s<br/>accel 0.5 m/s² · 2.0 rad/s²<br/>→ cmd_vel_smoothed"]
  S --> C["collision_monitor<br/>→ cmd_vel"]
  C --> D["diff_drive_controller"] --> O["OpenCR wheels"]
```

- Each input drops out if no new command arrives within its timeout → if the sending node dies, the wheels stop.
- Rotation cap 1.0 rad/s: fast rotation breaks localization, so every rotation is capped here.
- `collision_monitor`: the stop polygon is 6 cm in front of the body (x 0–0.13, y ±0.14), the slowdown polygon 20 cm in front (x 0–0.27, y ±0.17, 0.6×). Walls are always close in the maze, so rotation is not slowed (`slowdown_rotation=false`). It does not monitor during teleop or `cmd_vel_recycle` (the step that closes in on an object) — otherwise it would treat the target itself as an obstacle and stop.

---

## 7. Arm command chain

Instead of swapping controllers, `joint_state_mux` picks **the live command with the highest priority** among several joint command topics (`engine/engine.cpp`).

```mermaid
flowchart LR
  MV["MoveIt executor"] --> JT["joint_trajectory_controller<br/>→ arm_joint_command_moveit (10)"]
  TR["mission tracking skill<br/>arm_servo/joint_target"] --> SV["arm_servo<br/>→ arm_joint_command_servo (40)"]
  MS["mission_manager · vla_pilot<br/>arm_joint_command_mission (50)"]
  TP["viz manual control<br/>arm_joint_command_teleop (100)"]
  JT & SV & MS & TP --> MUX["joint_state_mux<br/>→ arm_joint_command"]
  MUX --> AC["arm_command_controller<br/>(forward command, always on)"] --> O["OpenCR A line → arm"]
```

- Joints: `joint1~4` + `gripper_left_joint` (gripper in m per finger, −0.010 = fully closed to 0.019).
- Joint limits (`engine/nodes/mission/mission_policy.hpp`): joint1–3 ±π, joint4 −1.79–2.04 rad. Shared by MoveIt and `arm_servo`.
- MoveIt parameters: joint velocity 0.35 rad/s · acceleration 1.0, Cartesian moves 0.08 m/s, minimum end-effector height −0.005 m in base_link (down to 5 mm above the floor — to pick up objects on the floor). Named poses are read from `artifacts/srf_recycling_ws/configs/poses/manipulator.json`.

---

## 8. Localization · TF

```text
map ──(cartographer_node)──▶ odom ──(ekf_filter_node)──▶ base_footprint ──(robot_state_publisher, URDF)──▶ base_link → base_scan · imu_link · link1~5 · camera_* · pi_camera_*
```

- `diff_drive_controller` publishes only the `odom` topic, not TF (`publish_tf=false`). The EKF publishes TF.
- The EKF uses only wheel **velocities** (linear · angular) and the IMU gyro. Trusting wheel angles directly makes the heading drift whenever the wheels slip.
- Cartographer heavily penalizes deviation from the predicted pose (`translation/rotation_delta_cost_weight` 50 with the camera, 4 with the lidar) — so people and objects don't drag the scan match away.

---

## 9. Main topics · services · actions

Published by the engine base (devices · status):

| Name | Kind | By | Content |
|---|---|---|---|
| `imu` | topic Imu | OpenCrImuSensor | 50 Hz poll (firmware 20 Hz), `imu_link` |
| `scan` | topic LaserScan | Lds03Sensor | 10 Hz, `base_scan` |
| `camera/color/image_raw` · `camera/depth/image_rect_raw` | topic Image | RealSenseSensor | JPEG · 16UC1 mm |
| `odom` · `joint_states` | topic | `diff_drive_controller` · `joint_state_broadcaster` | Wheel odometry · joint state |
| `diagnostics` | topic | robot_status · drivers · system agent | OpenCR · LDS-03 · D435 · machine resources |
| `arm_status` | topic String | robot_status | `present=…;err=…` arm summary (0.5 s) |
| `cmd_vel_teleop` · `cmd_vel_nav` · `cmd_vel_recycle` → `cmd_vel` | topic Twist | §6 | Wheel command chain |
| `arm_joint_command_*` → `arm_joint_command` | topic JointState | §7 | Arm command chain |
| `arm/set_torque` | service SetBool | robot_status | Torque for the whole arm |
| `arm/set_torque_joints` | service String | robot_status | `"1,0,,1,"` = joint1–4 · gripper (1 on · 0 off · blank unchanged) |
| `arm/stop` · `arm/reset` | service | robot_status | Stop at current pose · reboot motors (`all` · joint number · `gripper`) |
| `buzzer` · `buzzer/melody` | service | robot_status | Beep (Hz · ms) · named melody |
| `buzzer/play` | topic String | → robot_status | Melody name (the mission plays one per stage) |

Published by the recycling nodes, `object_detector` included (details in each node's doc):

| Name | Kind | Node |
|---|---|---|
| `recycle` | action (String) | mission_manager — recycling · skill commands |
| `recycle/status` · `skills/status` | topic (latched) | mission_manager |
| `recycle/stop` · `recycle/policies` · `skills/stop` | service | mission_manager |
| `object_detector/seen` · `tracks` · `shapes` · `held` · `status`, `camera/fov` | topic | object_detector (PC) |
| `object_detector/watch` · `set_watch` · `model` · `remember` · `forget` · `shape_lock` · `shape_reset` · `set_shape_class` | service | object_detector (PC) |
| `object_detector/lock` | topic (input) | object_detector (PC) |
| `vla_pick` | action | vla_pilot |
| `vla_pilot/status` · `vla_pilot/model` | topic · service | vla_pilot |
| `nav_cell/plan` · `goto` · `preview` · `cancel` | service | nav_cell_planner |
| `navigate_through_poses` · `compute_path_through_poses` · `move_action` | action (srf) | bt_navigator · planner_server · move_group |

---

## 10. Config files (`artifacts/srf_recycling_ws/configs/`)

The location can be changed with environment variables (`SRF_RECYCLING_WS_ARTIFACTS_DIR` for the root of everything, or one by one: `SRF_RECYCLING_WS_CONFIG_DIR` · `SRF_RECYCLING_WS_CALIBRATION_DIR` for `artifacts/srf_recycling_ws/configs`, `SRF_RECYCLING_WS_POLICY_DIR` for `artifacts/srf_recycling_ws/configs/policy/mission`). These are values kept outside the code so they can be changed without retraining.

| File | Read by | When | Content |
|---|---|---|---|
| `ml/model.json` | object_detector · vla_pilot (`engine/nodes/model_config.hpp`) | At startup · the node rewrites it when a model is picked in viz | `{"detector":{"model"}, "vla":{"model","url"}, "planner":{"mode"}}` models to use and how to pick |
| `poses/manipulator.json` | engine (MoveIt poses) · mission | At engine startup · on every mission command | Named arm poses (`stow` · `cruise`) and motions (push · pull · knock) |
| `policy/mission/*.yaml` | mission_manager · vla_pilot | On every command | Mission policies (`default` · `vla` · `vla-local`, format in `schema.yaml`) |
| `detector/real_realsense_ignore.json` (`sim_…`) | object_detector | At startup | `rgb`: filters false detections by per-class box area · `depth`: filters depth-only shape detections (gripper mask · walls · long objects · height) |
| `detector/real_realsense_gripper_ignore_mask.json` (`sim_…`) | object_detector | At startup | Region of the wrist image where the gripper is visible (polygons per gripper opening — `rgb`: filters detection boxes in color image coordinates; `depth`: erases depth pixels in depth image coordinates. Simulator depth is measured with `tools/gripper-mask/make_depth_mask.py`; real-robot depth is still an approximation converted from rgb by field of view) |
| `offset/real_vla_gripper_offset.json` (`sim_…`) | mission_manager · vla_pilot | On every command | Aim offset (px), VLA joint offset (rad) |

Values inside the engine (Nav2 · MoveIt · collision monitor · controller parameters) are not in files but in code, in `engine/engine.cpp`.

`engine/nodes/server_health.hpp` is a function that lets a node poll the detector · VLA server's `GET /health` itself and put the result on that node's status topic — if viz connected to the server from the browser, it couldn't tell whether "the robot can reach the server".

---

## 11. Rates

| What | Rate | Source |
|---|---|---|
| Controllers | 100 Hz | `control_period 0.01` |
| Device read · write (OpenCR) | 50 Hz | `control_read/write_period 0.02` |
| OpenCR → `S` · `I` · `M` lines | 20 Hz | firmware `STATUS_HZ` |
| IMU sensor poll · EKF | 50 Hz | `imu_period` · `frequency` |
| Lidar | 10 Hz | `scan_period` |
| Camera poll / depth publish cap | 60 Hz / 30 Hz (stream 30 fps) | `real/run.cpp` |
| Nav2 controller | 50 Hz | `controller_frequency` |
| velocity_smoother | 100 Hz | `frequency` |
| local costmap | 10 Hz | `update_frequency` |
| robot_status diagnostics / `arm_status` | 1 s / 0.5 s | `robot_status_node.cpp` |

---

## 12. Folder map

```text
engine/
├── main.cpp                 real-robot binary entry → run_engine(…, "full")
├── run.cpp · run.hpp        arguments · env vars → Context · devices · Engine (real robot)
├── engine.cpp · engine.hpp  Engine: options → node assembly · start / stop
├── description/             URDF · SRDF · meshes (srf_recycling_ws_description)
└── nodes/
    ├── status/              robot_status
    ├── model_config.hpp     read · write artifacts/srf_recycling_ws/configs/ml/model.json
    ├── server_health.hpp    AI server /health check
    ├── mission/             mission_manager · skills · policies
    ├── camera/              gripper mask · detection filters (shared with object-detector)
    ├── map_cells.hpp        free · wall cells of the map
    ├── nav/                 nav_cell_planner
    └── vla/                 vla_pilot
object-detector/             the PC program: object_detector · 3D reconstruction · window
cartographer/                SLAM as a PC program (run-cartographer.sh)
tools/cross/                 Pi cross-build · deploy
```

Hardware drivers (device + sensor / control node) live in `../../libs/opencr-srf`, `../../libs/lds03-srf`, `../../libs/realsense-srf`; the OpenCR firmware is in `../../libs/opencr-srf/firmware/`.
Shared nodes live in their own repos under `../../libs/`, named in the node list above; the core (nodes, topics, executor) is `../../libs/srf-engine`.
