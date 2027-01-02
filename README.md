English · [한국어](README_KO.md)

# srf-examples

**Whole robots to build, run and change.** Complete applications made with SRF. The same code runs in the simulator on a PC and on the robot. [See it on the site](https://dooboostore-robotics.github.io/package/srf-examples).

![A simulated room with a wooden floor, a ramp, boxes and two robots, one of them with an arm](docs/images/front/hero.jpg)

*A room in the simulator with two TurtleBot3 robots, one of them with an arm.*

| Start in the simulator | Look at one that is done | Then make your own |
|---|---|---|
| No robot needed. [Getting started](#getting-started) builds the recycling robot and starts it in the simulator. | Sorting recycling, several robots on one map, one robot that copies another. | [Start your own robot project](#start-your-own-robot-project) begins with one node and adds the rest step by step. |

## What is inside

Complete robot applications built on [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework. Each example is a workspace you can build and run: on the real robot (Raspberry Pi) and in the simulator on a PC, with the same code.

| Example | What it is |
|---|---|
| [recycling-ws](examples/recycling-ws/README.md) | Recycling-sorting robot: a TurtleBot3 Manipulation (Waffle Pi + OpenMANIPULATOR-X) with a wrist RealSense D435 finds cans, PET bottles and paper cartons in a maze, picks them up and drops each into the right bin. Mission skills, object detection, web viewer, MuJoCo simulator, ML tooling. |
| [default-ws](examples/default-ws/README.md) | Base TurtleBot3 workspace: OpenCR + LDS-03 on the Pi, SLAM, navigation, arm control, Qt and web viewers. A starting point for your own robot. |
| [multi-snake-formation-driving](examples/multi-snake-formation-driving/README.md) | Several robots in one line: number n follows number n−1. When one leaves to charge the others close the gap, and it comes back at the end. One control room on the PC gives the order, goals and chargers. |
| [multi-control-ws](examples/multi-control-ws/README.md) | Several real robots (two Raspberry Pi TurtleBots) driven from one PC web viewer: robots connect out to the PC, each keeps its own state; 2D / 3D map views draw them over one floor map with a per-robot table of displays, maps (with origin · id) can be copied between robots, markers are per robot. Simulators run several on one PC. |
| [physical-ai-ws](examples/physical-ai-ws/README.md) | Leader and follower: a person moves one TurtleBot with an arm by hand, a second one does the same, and it is recorded. Also a digital twin of the robot (srf-twin). Simulator only so far, not yet run on the real robots. |
| [swarm](examples/swarm/README.md) | 48 drones, two leaders, one operator: when a leader dies its drones move to the other one and the show goes on. Simulator only, no real drone has flown it. |
| [rgbd-slam](examples/rgbd-slam/README.md) | Walk with a depth camera (RealSense) in the hand and get a map: no wheels, no lidar. Real camera, simulator or a recording. |
| [iphone-slam](examples/iphone-slam/README.md) | SLAM with nothing but an iPhone: position, 2D map and colored 3D map in the browser. |
| [openarm](examples/openarm/README.md) | The two arms of OpenArm: looked at and moved by hand, or followed from two phones. In the simulator; the real arms have not been run yet. |
| [manipulator](examples/manipulator/README.md) | One arm on a bench with a wrist camera: compares planners, swaps learned policies while running, finds the physical values of the arm. Simulator only so far. |
| [twin](examples/twin/README.md) | Digital twin: measures a robot and its world, then runs them in the simulator. |
| [rl_recycling](examples/rl_recycling/README.md) | The recycling robot with driving it learned, compared with the original controller. Simulator only. |
| [points-map-surface](examples/points-map-surface/README.md) | 2D and 3D maps from lidar scans and point clouds, and driving on them. Simulator only. |
| [chameleon](examples/chameleon/README.md) | Four OpenMANIPULATOR-X as legs on TurtleBot3 plates: walks on its grippers, takes poses, maps and navigates, picks a thing up with a front leg and puts it on its back. Simulator only, no real one has been built. |

## Flow

```mermaid
flowchart LR
    HW["robot hardware"] <--> D
    SIM["srf-simulator<br/>stand-in devices"] <--> D
    subgraph APP["your app"]
        D["driver nodes<br/>wheels · lidar · camera"] <-->|topics| L["library nodes<br/>SLAM · navigation · arm"]
        L <-->|"topics · actions"| Y["your nodes"]
    end
    APP <-->|network| V["viewers<br/>web · Qt · terminal"]
    APP <-->|network| C["srf command"]
```

The same app runs on the robot and in the simulator: only the devices under the driver nodes change. How nodes, topics and the network work: [srf-engine](https://github.com/dooboostore-robotics/srf-engine).

## Layout

```
libs/                     the libraries and tools these examples use, as git submodules
  srf/                    the srf command (topic · service · bag), srf::bag recording, and the family's docs
  srf-engine/             the core library: nodes, topics, actions, peer network
  srf-nav/                navigation: Nav2-style stack, navigator, velocity smoother, collision monitor
  srf-manipulation/       arm: MoveIt-style planning, arm servo, URDF arm chain
  srf-tf/                 coordinate transforms: TF buffer, listener, broadcasters, robot_state_publisher
  srf-localization/       wheel odometry and the odometry + IMU EKF
  srf-map/                map files (nav2 map.yaml + PGM) and map markers / zones
  srf-cartographer/       2D SLAM: mapping and localization
  srf-control/            hardware control (ros2_control style): controllers, each a node in the control loop
  srf-mux/                command muxes: twist_mux, joint_state_mux
  srf-drone-swarm/        drones flying together: one plan, leaders, members
  srf-teleop/             driving by hand: leader_follower, teleop panels for the viewers
  srf-imu/                imu_merge: several IMUs into one
  srf-lidar/              lidar_merge: several 2D lidar scans into one
  srf-point-cloud/        point_cloud_merge: several point clouds into one
  srf-point-cloud-reconstruction/  3D surface (TSDF) and objects from point clouds
  srf-scheduler/          cron-style scheduler: action goals at set times
  srf-system-agent/       the node on the robot's OS: resources, commands, terminal (+ viewer panels)
  srf-viz/                viewers: Qt (3D/2D), web, terminal
  srf-simulator/          MuJoCo-based simulator core and truth view
  srf-twin/               digital twin: a sensed map as a simulator world, calibration, live mirror
  srf-gym/                Python tools for learning in the simulator (reinforcement learning)
  opencr-srf/             ROBOTIS OpenCR driver (wheels, arm, IMU) + board firmware
  lds03-srf/              ROBOTIS LDS-03 lidar driver
  openarm-srf/            OpenArm driver (two arms): simulator and CAN, not on the real arms yet
  realsense-srf/          Intel RealSense D400 camera driver
  iphone-srf/             iPhone on USB or Wi-Fi: IMU, camera, depth (SensorStream app)
  android-srf/            Android phone over USB or Wi-Fi: IMU (SensorServer app)
  browser-srf/            the sensors of a browser (phone, PC) as topics: a tab of the web viewer
  picam-srf/              Raspberry Pi camera (CSI, libcamera)
  ros2-bridge-srf/        the ROS 2 bridge. The examples do not need it
  data-studio/            robot learning data: detection labels (the labeler), recordings cut into episodes (the editor)
  dooboostore-develop/packages/  web component framework (SWC): only needed to rebuild a web page that is built with it
examples/recycling-ws/      example: recycling-sorting robot
examples/default-ws/        example: base TurtleBot3 workspace
examples/multi-control-ws/  example: several robots, one web viewer
examples/multi-snake-formation-driving/  example: robots driving in one line
examples/physical-ai-ws/    example: leader and follower robot, digital twin
examples/swarm/             example: 48 drones flying together
examples/chameleon/         example: four arms that walk
examples/rgbd-slam/         example: SLAM with a depth camera in the hand
examples/iphone-slam/       example: SLAM with an iPhone
examples/openarm/           example: the two arms of OpenArm
examples/manipulator/       example: one arm on a bench
examples/twin/              example: digital twin
examples/rl_recycling/      example: the recycling robot with learned driving
examples/points-map-surface/example: 2D and 3D maps, and driving on them
tests/                    test apps and scenarios that use several libraries (simulator, arm-planning, robot-cameras, robot-description, service-events, smoke, openarm-recycling)
templates/my-app/         starting point for your own app — see "Start your own robot project"
```

The examples do not need the [ROS 2 bridge](https://github.com/dooboostore-robotics/ros2-bridge-srf). Only a build with `-D<APP>_WITH_ROS2=ON` uses it. Say where it is too: `-D<APP>_ROS2_BRIDGE_DIR=<this repository>/libs/ros2-bridge-srf`.

The examples find the libraries at `../../libs/<name>`; each library also builds on its own (see its README).

### How every app is laid out

The apps in `examples/`, `tests/` and `templates/` all have the same shape. A folder an app does not need is not there; an extra program has its own named folder (`twin-meter/`, `object-detector/`, ...).

```
<app>/
  build.sh  run-real.sh  run-simulator.sh  run-viz-web.sh  run-viz-qt.sh  run-viz-tui.sh  run-tests.sh  stop-*.sh
  configs/     app.yaml · robots/ (URDF + meshes) · simulator/robots/ (one file per robot) · simulator/worlds/ · lang/ (the texts on the screen)
  engine/      the same for real and simulator · nodes/ (x_node.*, class XNode) · hardware/ (the real parts: wires, boards) · devices/sensor/ and devices/control/ (what the control loop reads, and writes)
  real/        the program on the robot
  simulator/   the program on the PC with simulated devices · hardware/ (the stand-ins) · robots/ · world/ · panels/
  viz/         web/ · qt/ · tui/
  firmware/    the robot board's program
  tests/  tools/  docs/  ml/
  artifacts/   what the app makes: maps, models, recordings
```

`configs/simulator/robots`, `configs/simulator/worlds`, `configs/robots` and `firmware` are **deliberate copies**: every app has its own, so one robot can differ from the next. Do not merge them.

The driver libraries have the same folders: `hardware/`, `devices/sensor/`, `devices/control/` and `nodes/`.

## Getting started

Copy the blocks in order: they build the recycling robot (engine, simulator, web viewer) and start it in the simulator. Steps 1–4 were run as written on macOS (fresh clone); step 5 and the Ubuntu blocks are not yet verified end to end.

### 1. System packages

CMake 3.25 or newer, a C++20 compiler, git, pkg-config, zlib, zstd, libsodium, libjpeg and Qt 6 (the simulator window). MuJoCo and the srf libraries come with the repo.

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake pkgconf zstd libsodium qt jpeg-turbo
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake pkg-config git zlib1g-dev libzstd-dev libsodium-dev libjpeg-dev qt6-base-dev
sudo apt install -y qt6-multimedia-dev      # optional: the simulator's buzzer sound
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).


### 2. Get the source

```bash
git clone --recursive https://github.com/dooboostore-robotics/srf-examples.git && cd srf-examples
```

`--recursive` also fetches the srf libraries under `libs/` (git submodules, over https). Already cloned without it? Run `git submodule update --init`.

### 3. Build

```bash
cd examples/recycling-ws && ./build.sh
```

`./build.sh` configures and builds the robot engine, the `srf` command, the simulator and the web viewer (on a Raspberry Pi only the engine). Builds go to `build-mac/` on macOS and `build/` on Linux, plus `../libs/srf/build-mac` / `build` for the viewer. The first build compiles MuJoCo too and takes several minutes.

### 4. Test

```bash
./run-tests.sh
```

It runs `srf_engine_tests`, `srf_simulator_tests`, `srf_bag_tests` and `srf_recycling_ws_tests`; each prints `all tests passed (N ran)`.

### 5. Run it in the simulator

```bash
./run-simulator-vizweb.sh
```

It prints `[run-simulator-vizweb] http://localhost:8080/  (simulator 127.0.0.1:9000)`. The simulator window shows the maze, and <http://localhost:8080/> shows what the robot sees: map, lidar, cameras, its pose. In the web viewer's 분리수거 (Recycling) panel, send `분리수거해` ("sort the recycling") and the robot starts its mission. Ctrl-C stops both. On a machine without a display (SSH, a container), run it as `QT_QPA_PLATFORM=offscreen ./run-simulator-vizweb.sh` and open the web viewer from another machine (port 8080).

More: AI servers, real robot, maps — [recycling-ws/README.md](examples/recycling-ws/README.md); the full setup (Python environments, models, deploying to the robot) — [recycling-ws/docs/setup.md](examples/recycling-ws/docs/setup.md). [default-ws](examples/default-ws/README.md) builds the same way (`cd ../default-ws && ./build.sh`).

### Troubleshooting

- **`[build] Qt6 Widgets가 필요하다`** (Qt6 Widgets needed) — Qt or pkg-config is missing: install `qt` and `pkgconf` (macOS) / `qt6-base-dev` and `pkg-config` (Ubuntu).
- **`fatal: not a git repository` or empty `libs/` folders** — the submodules were not fetched: `git submodule update --init`.
- **`CMake 3.25 or higher is required`** — Ubuntu 22.04's CMake is too old; install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The web viewer page stays empty** — the simulator did not come up; its log is `/tmp/srf_recycling_ws_simulator.log`. Port 9000 or 8080 already taken? Stop the other program or pass `--port`.
- **`qt.qpa.xcb: could not connect to display`** — no display; use `QT_QPA_PLATFORM=offscreen` as above.

## Start your own robot project

Copy [templates/my-app](templates/my-app): a small complete app with a robot, a simulator, a web viewer and one node of your own, laid out like every app here. Its [README](templates/my-app/README.md) says what each folder is for.

### 1. Copy the template and add the libraries

The same system packages as in [Getting started](#1-system-packages).

```bash
git clone --recurse-submodules https://github.com/dooboostore-robotics/srf-examples.git   # skip if you have it
```

```bash
cp -R srf-examples/templates/my-app my-app && cd my-app && git init
for lib in srf-engine srf srf-mux srf-control srf-tf srf-map srf-localization srf-point-cloud-reconstruction srf-cartographer srf-nav srf-viz srf-teleop opencr-srf lds03-srf srf-simulator; do
  git submodule add https://github.com/dooboostore-robotics/$lib.git libs/$lib
done
```

### 2. Give it your name

```bash
name=sweeper   # letters, digits and _
grep -rlI my_app . --exclude-dir=libs --exclude-dir=build --exclude-dir=.git | while read -r file; do sed -i.bak "s/my_app/$name/g" "$file" && rm "$file.bak"; done
mv configs/robots/my_app_description "configs/robots/${name}_description"
```

### 3. Run it

```bash
./run-simulator.sh     # the app in the simulator: a window, W A S D drives
./run-viz-web.sh       # in a second terminal, then open http://localhost:8080/
./build/srf/srf topic echo nearest_obstacle   # in a third one: what your node says
```

The first build fetches and builds MuJoCo and takes some minutes. The window shows the room, the web page shows what the app sees: the lidar, the map it makes, its place. Your node is `engine/nodes/nearest/`. On the robot: `./run-real.sh`, and `SERVER=ROBOT_IP:9000 ./run-viz-web.sh` on the PC.

### 4. Pick what your robot needs

Add a library in `CMakeLists.txt` and its nodes in `engine/engine.cpp`:

| Library | Gives you | CMake target |
|---|---|---|
| [srf-engine](https://github.com/dooboostore-robotics/srf-engine) | **Always.** Nodes, topics, timers, parameters, services, actions, PeerNetwork | `srf_engine::srf_engine` |
| [srf-nav](https://github.com/dooboostore-robotics/srf-nav) | Navigation: Nav2-style planners, controllers, costmaps, navigator, velocity smoother, collision monitor | `srf_nav::srf_nav` (needs srf-tf and srf-map) |
| [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) | Arm planning: MoveIt-style move_group, kinematics, arm servo | `srf_manipulation::srf_manipulation` |
| [srf-tf](https://github.com/dooboostore-robotics/srf-tf) | **Almost always.** TF: buffer, listener, broadcasters, robot_state_publisher (URDF → TF), tf_echo | `srf_tf::srf_tf` |
| [srf-localization](https://github.com/dooboostore-robotics/srf-localization) | Wheel odometry (diff_drive_odometry) and the odometry + IMU EKF | `srf_localization::srf_localization` |
| [srf-map](https://github.com/dooboostore-robotics/srf-map) | Map files (nav2 `map.yaml` + PGM), map_server, map_saver and map_catalog, and the map_marker node (named markers, keepout / speed zones) | `srf_map::srf_map` |
| [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer) | 2D SLAM: builds a map from lidar scans, or localizes in an existing one | `srf_cartographer::srf_cartographer` |
| [srf-control](https://github.com/dooboostore-robotics/srf-control) | Hardware control (ros2_control style): hardware interface, joint state broadcaster, trajectory, forward command and diff drive controllers | `srf_control::srf_control` |
| [srf-mux](https://github.com/dooboostore-robotics/srf-mux) | Command muxes: twist_mux (navigation, teleop, … → one velocity command), joint_state_mux (the same for arm joints) | `srf_mux::srf_mux` |
| [srf-drone-swarm](https://github.com/dooboostore-robotics/srf-drone-swarm) | Drones flying together: plans that do not collide, leader and member nodes, device interfaces | `srf_drone_swarm::srf_drone_swarm` |
| [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop) | Driving by hand: the viewers' teleop panel and keys, and leader_follower (a robot moved by hand drives another) | `srf_teleop::viz_web` / `viz_qt` / `viz_tui` · `srf_teleop::srf_teleop` |
| [srf-imu](https://github.com/dooboostore-robotics/srf-imu) | imu_merge: several IMUs (board, phone, …) → one `imu/data` | `srf_imu::srf_imu` |
| [srf-lidar](https://github.com/dooboostore-robotics/srf-lidar) | lidar_merge: several 2D lidars (front, rear, …) → one `merged/scan` | `srf_lidar::srf_lidar` |
| [srf-point-cloud](https://github.com/dooboostore-robotics/srf-point-cloud) | point_cloud_merge: the point clouds of several sensors → one, in one frame at one time | `srf_point_cloud::srf_point_cloud` |
| [srf-point-cloud-reconstruction](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction) | 3D reconstruction in the spirit of nvblox: a TSDF surface and the objects on the floor from a camera's point cloud | `srf_point_cloud_reconstruction::srf_point_cloud_reconstruction` |
| [srf-scheduler](https://github.com/dooboostore-robotics/srf-scheduler) | Cron-style scheduler: sends action goals at set times, keeps run history | `srf_scheduler::srf_scheduler` |
| [srf-system-agent](https://github.com/dooboostore-robotics/srf-system-agent) | The node on the robot's OS: CPU / RAM / GPU / temperatures, shell commands, web terminal; viewer panels in `viz/` | `srf_system_agent::srf_system_agent` · `srf_system_agent::viz_web` / `viz_qt` / `viz_tui` |
| [srf-viz](https://github.com/dooboostore-robotics/srf-viz) | Viewers: web (browser), terminal (SSH), Qt (needs Qt6) | `srf_viz::web` · `srf_viz::tui` · `srf_viz::qt` |
| [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) | MuJoCo simulator, worlds, a TurtleBot, truth view (Qt6) | `srf_simulator::srf_simulator` · `srf_simulator::assets` · `srf_simulator::qt` |
| [srf-twin](https://github.com/dooboostore-robotics/srf-twin) | Digital twin on top of srf-simulator: calibration, live mirror, a sensed map as the world (Qt6). Not yet used with a real robot | `srf_twin::srf_twin` |
| [srf-gym](https://github.com/dooboostore-robotics/srf-gym) | Reinforcement learning in the simulator, laid out like Isaac Lab, exported to ONNX | Python package `srf_gym` |
| [srf](https://github.com/dooboostore-robotics/srf) | The `srf` command (topic · service · bag · discover) and in-process recording | `srf::bag` |
| [iphone-srf](https://github.com/dooboostore-robotics/iphone-srf) | An iPhone on USB or Wi-Fi as an IMU, camera and depth sensor (SensorStream app). From a real iPhone come the IMU and GPS, and over Wi-Fi depth and the colored point cloud | `iphone_srf::iphone_srf` · `iphone_srf::viz_web` / `viz_qt` / `viz_tui` |
| [android-srf](https://github.com/dooboostore-robotics/android-srf) | An Android phone as an IMU (SensorServer app). Not yet tried with a real phone | `android_srf::android_srf` · `android_srf::viz_web` / `viz_qt` / `viz_tui` |
| [browser-srf](https://github.com/dooboostore-robotics/browser-srf) | Any phone or PC as sensors, from its browser and without an app: motion, touches, buttons, camera, microphone, GPS as topics, from the tab "Input" of the web viewer. Not yet tried with a real phone | `browser_srf::viz_web` |
| [picam-srf](https://github.com/dooboostore-robotics/picam-srf) | The Raspberry Pi camera (CSI, libcamera) as a color camera. Not yet tried with a real Raspberry Pi | `picam_srf::picam_srf` · `picam_srf::hardware` · `picam_srf::viz_web` / `viz_qt` / `viz_tui` |
| [openarm-srf](https://github.com/dooboostore-robotics/openarm-srf) | OpenArm, two arms with grippers: E-STOP, limits, srf-control hardware interface. The arms of the simulator and real ones on CAN. It has not run on real arms yet | `openarm_srf::openarm_srf` · `openarm_srf::hardware` (CAN, Linux) · `openarm_srf::simulator` |
| [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf) · [lds03-srf](https://github.com/dooboostore-robotics/lds03-srf) · [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) | Hardware drivers: ROBOTIS OpenCR board (wheels, arm, IMU), LDS-03 lidar, RealSense D400 camera (libjpeg; librealsense2 for the real camera) | `opencr_srf::opencr_srf` · `lds03_srf::lds03_srf` · `realsense_srf::realsense_srf` |

### 5. Where to go next

- A full application — mission logic, object detection, a camera, its own simulator and web panels: [recycling-ws](examples/recycling-ws/README.md).
- Each library's README has its own Getting started and API notes.

## Working with the submodules

Each `libs/<name>` is its own git repository, pinned to the commit these examples were tested with. srf-examples records only that commit, not the library's files.

**Pull srf-examples and the matching library commits:**

```bash
git pull --recurse-submodules
git submodule update --init --recursive    # also picks up a library added since your clone
```

`git config submodule.recurse true` once makes plain `git pull` / `git checkout` do this for you.

**Move a library to its latest `main`** (all of them: drop the path):

```bash
git submodule update --remote libs/srf     # or any other libs/<name>
cd examples/recycling-ws && ./build.sh && ./run-tests.sh   # check the examples still build and pass
git add libs/srf && git commit -m "libs/srf: update"
```

**Change a library from here.** After `submodule update` a library is on a detached HEAD (`git status` in it says "HEAD detached"); commits made there belong to no branch and are easy to lose. Switch to the branch first:

```bash
cd libs/srf-engine
git switch main && git pull
# edit, build, test …
git commit -am "…" && git push            # push the library first
cd ../..
git add libs/srf-engine && git commit -m "libs/srf-engine: …"   # then record the new commit here
```

Push the library before srf-examples, or others get a pointer to a commit they can't fetch.

**Troubleshooting**

| Symptom | Fix |
|---|---|
| `libs/<name>` is empty, CMake can't find `../libs/<name>` | `git submodule update --init --recursive` |
| `git status` shows `modified: libs/<name> (new commits)` you didn't make | you pulled without the submodules: `git submodule update --recursive` |
| `... but it did not contain <sha>` or `not our ref` on update | the library commit wasn't pushed; ask whoever committed it to push the library |
| An older clone still points at `srf-libs/` or SSH URLs | `git submodule sync --recursive && git submodule update --init --recursive`, then delete the old `srf-libs/` folder |
