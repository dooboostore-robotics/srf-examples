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
| [multi-control-ws](examples/multi-control-ws/README.md) | Several real robots (two Raspberry Pi TurtleBots) driven from one PC web viewer: robots connect out to the PC, each keeps its own state; 2D / 3D map views draw them over one floor map with a per-robot table of displays, maps (with origin · id) can be copied between robots, markers are per robot. Simulators run several on one PC. |
| [physical-ai-ws](examples/physical-ai-ws/README.md) | Leader and follower: a person moves one TurtleBot with an arm by hand, a second one does the same, and it is recorded. Also a digital twin of the robot (srf-twin). Simulator only so far, not yet run on the real robots. |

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
  srf-control/            hardware control (ros2_control style): controller manager and controllers
  srf-mux/                command muxes: twist_mux, joint_state_mux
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
  realsense-srf/          Intel RealSense D400 camera driver
  iphone-srf/             iPhone on USB: IMU, camera, depth (SensorStream app)
  android-srf/            Android phone over USB or Wi-Fi: IMU (SensorServer app)
  picam-srf/              Raspberry Pi camera (CSI, libcamera)
  data-studio/            robot learning data: detection labels (the labeler), recordings cut into episodes (the editor)
  dooboostore-develop/packages/  web component framework (SWC): only needed to rebuild a web page that is built with it
examples/recycling-ws/      example: recycling-sorting robot
examples/default-ws/        example: base TurtleBot3 workspace
examples/multi-control-ws/  example: several robots, one web viewer
examples/physical-ai-ws/    example: leader and follower robot, digital twin
tests/                    test apps and scenarios that use several libraries (rgbd-slam, rl_recycling, points-map-surface, simulator, twin)
templates/my-robot/       starting point for your own robot — see "Start your own robot project"
```

Not a submodule: the [ROS 2 bridge](https://github.com/dooboostore-robotics/ros2-bridge-srf) — the examples don't need it. To build an example with `-D<APP>_WITH_ROS2=ON`, clone it next to srf-examples (`../ros2-bridge-srf`).

The examples find the libraries at `../../libs/<name>`; each library also builds on its own (see its README).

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

More: AI servers, real robot, maps — [recycling-ws/README.md](examples/recycling-ws/README.md); the full setup (Python environments, models, deploying to the robot) — [recycling-ws/documents/setup.md](examples/recycling-ws/documents/setup.md). [default-ws](examples/default-ws/README.md) builds the same way (`cd ../default-ws && ./build.sh`).

### Troubleshooting

- **`[build] Qt6 Widgets가 필요하다`** (Qt6 Widgets needed) — Qt or pkg-config is missing: install `qt` and `pkgconf` (macOS) / `qt6-base-dev` and `pkg-config` (Ubuntu).
- **`fatal: not a git repository` or empty `libs/` folders** — the submodules were not fetched: `git submodule update --init`.
- **`CMake 3.25 or higher is required`** — Ubuntu 22.04's CMake is too old; install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The web viewer page stays empty** — the simulator did not come up; its log is `/tmp/srf_recycling_ws_simulator.log`. Port 9000 or 8080 already taken? Stop the other program or pass `--port`.
- **`qt.qpa.xcb: could not connect to display`** — no display; use `QT_QPA_PLATFORM=offscreen` as above.

## Start your own robot project

Combine the libraries into a robot of your own: a driver node, a library node and a node you write, in one program that viewers and the `srf` command attach to. The same files are in [templates/my-robot](templates/my-robot) — copy them instead of the two `cat` blocks if you have this repo. Every block was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines.

### 1. Make the project and add the libraries

Prerequisites — CMake 3.25+, a C++20 compiler, git, zlib, zstd and libsodium (no Qt, libjpeg or pkg-config needed for this one). **macOS**:

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

Then:

```bash
mkdir my-robot && cd my-robot && git init
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf.git libs/srf
git submodule add https://github.com/dooboostore-robotics/srf-nav.git libs/srf-nav
git submodule add https://github.com/dooboostore-robotics/lds03-srf.git libs/lds03-srf
git submodule add https://github.com/dooboostore-robotics/srf-viz.git libs/srf-viz
git submodule add https://github.com/dooboostore-robotics/srf-teleop.git libs/srf-teleop
```

Pick what your robot needs:

| Library | Gives you | CMake target |
|---|---|---|
| [srf-engine](https://github.com/dooboostore-robotics/srf-engine) | **Always.** Nodes, topics, timers, parameters, services, actions, PeerNetwork | `srf_engine::srf_engine` |
| [srf-nav](https://github.com/dooboostore-robotics/srf-nav) | Navigation: Nav2-style planners, controllers, costmaps, navigator, velocity smoother, collision monitor | `srf_nav::srf_nav` (needs srf-tf and srf-map) |
| [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) | Arm planning: MoveIt-style move_group, kinematics, arm servo | `srf_manipulation::srf_manipulation` |
| [srf-tf](https://github.com/dooboostore-robotics/srf-tf) | **Almost always.** TF: buffer, listener, broadcasters, robot_state_publisher (URDF → TF), tf_echo | `srf_tf::srf_tf` |
| [srf-localization](https://github.com/dooboostore-robotics/srf-localization) | Wheel odometry (diff_drive_odometry) and the odometry + IMU EKF | `srf_localization::srf_localization` |
| [srf-map](https://github.com/dooboostore-robotics/srf-map) | Map files (nav2 `map.yaml` + PGM), map_server, map_saver and map_catalog, and the map_marker node (named markers, keepout / speed zones) | `srf_map::srf_map` |
| [srf-cartographer](https://github.com/dooboostore-robotics/srf-cartographer) | 2D SLAM: builds a map from lidar scans, or localizes in an existing one | `srf_cartographer::srf_cartographer` |
| [srf-control](https://github.com/dooboostore-robotics/srf-control) | Hardware control (ros2_control style): hardware interface, controller manager, joint state broadcaster, trajectory, forward command and diff drive controllers | `srf_control::srf_control` |
| [srf-mux](https://github.com/dooboostore-robotics/srf-mux) | Command muxes: twist_mux (navigation, teleop, … → one velocity command), joint_state_mux (the same for arm joints) | `srf_mux::srf_mux` |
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
| [iphone-srf](https://github.com/dooboostore-robotics/iphone-srf) | An iPhone on USB as an IMU, camera and depth sensor (SensorStream app). IMU and GPS work on a real iPhone; its camera did not arrive | `iphone_srf::iphone_srf` · `iphone_srf::viz_web` / `viz_qt` / `viz_tui` |
| [android-srf](https://github.com/dooboostore-robotics/android-srf) | An Android phone as an IMU (SensorServer app). Not yet tried with a real phone | `android_srf::android_srf` · `android_srf::viz_web` / `viz_qt` / `viz_tui` |
| [picam-srf](https://github.com/dooboostore-robotics/picam-srf) | The Raspberry Pi camera (CSI, libcamera) as a color camera. Not yet tried with a real Raspberry Pi | `picam_srf::picam_srf` · `picam_srf::device` · `picam_srf::viz_web` / `viz_qt` / `viz_tui` |
| [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf) · [lds03-srf](https://github.com/dooboostore-robotics/lds03-srf) · [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) | Hardware drivers: ROBOTIS OpenCR board (wheels, arm, IMU), LDS-03 lidar, RealSense D400 camera (libjpeg; librealsense2 for the real camera) | `opencr_srf::opencr_srf` · `lds03_srf::lds03_srf` · `realsense_srf::realsense_srf` |

No submodules? Each library can also come with CMake's FetchContent — replace the `add_subdirectory(libs/…)` lines of the next step with, for example:

```cmake
include(FetchContent)
FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_Declare(srf_nav GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-nav.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_Declare(lds03_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/lds03-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_engine srf_nav lds03_srf)   # engine first: the others use its srf_engine::srf_engine
```

### 2. The build file

```bash
cat > CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# srf libraries (git submodules under libs/). The engine goes first: every other library
# then uses this srf_engine::srf_engine instead of fetching its own.
set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/libs/srf-engine" CACHE PATH "srf-engine checkout")
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf)             # the srf command (build/libs/srf/srf) and srf::bag
add_subdirectory(libs/srf-nav)         # srf_nav::srf_nav
add_subdirectory(libs/lds03-srf)       # lds03_srf::lds03_srf
set(SRF_BUILD_VIZ OFF)                 # Qt viewer: turn on if Qt6 is installed
set(SRF_BUILD_VIZ_TUI OFF)             # terminal viewer: turn on to get it (downloads FTXUI)
add_subdirectory(libs/srf-viz)         # viewers
add_subdirectory(libs/srf-teleop)      # srf_teleop::viz_web: driving from the web viewer

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav lds03_srf::lds03_srf)   # srf_engine::srf_engine comes with them

add_executable(my_robot_viz viz.cpp)   # the web viewer
target_link_libraries(my_robot_viz PRIVATE srf_viz::web srf_teleop::viz_web)
CMAKE
```

### 3. The program

`StandInLidar` takes the place of the LDS-03 so this runs without hardware — the driver's node takes any `LdsDevice`, the way the simulator plugs in its own. `BaseNode` is your node: a timer, a subscription and two publishers.

```bash
cat > main.cpp <<'CPP'
// my_robot: a driver node (with a stand-in device), a library node and a node of your own,
// listening on port 9000 so viewers and the srf command can attach.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <thread>
#include <vector>

#include "lds03_srf/nodes/lds03_node.hpp"
#include "lds03_srf/lds_device.hpp"
#include "srf_engine/app.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {

// Stand-in for the LDS-03 lidar: a round wall 1.5 m away. On the robot, hand the node
// std::make_unique<lds03_srf::Lds03Device>("") instead (include "lds03_srf/lds03_device.hpp").
class StandInLidar final : public lds03_srf::LdsDevice {
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  std::optional<srf_engine::msgs::LaserScan> take_scan(double stamp) override {
    srf_engine::msgs::LaserScan scan;
    scan.header.stamp = stamp;
    scan.angle_increment = 2.0 * std::numbers::pi / 360.0;
    scan.angle_max = 2.0 * std::numbers::pi - scan.angle_increment;
    scan.range_min = 0.12;
    scan.range_max = 3.5;
    scan.ranges.assign(360, 1.5F);
    ++scans_;
    return scan;
  }
  [[nodiscard]] std::uint64_t scans() const override { return scans_; }
  [[nodiscard]] std::uint64_t bad_packets() const override { return 0; }
  [[nodiscard]] double scan_age() const override { return 0.0; }
  [[nodiscard]] const std::string& port() const override { return port_; }

 private:
  std::uint64_t scans_ = 0;
  std::string port_ = "stand-in";
};

// Your own node: a pretend wheel base. It drives from cmd_vel and publishes where it is
// (odom topic + odom → base_footprint TF) 20 times a second.
class BaseNode final : public srf_engine::Node {
 public:
  explicit BaseNode(srf_engine::Context& context) : Node(context, "base"), tf_(*this), static_tf_(*this) {
    static_tf_.send_transform({{now(), "base_footprint"}, "base_scan", {{0.0, 0.0, 0.17}, {}}});
    cmd_vel_ = subscribe<srf_engine::msgs::Twist>("cmd_vel", [this](const srf_engine::msgs::Twist& twist) { command_ = twist; },
                                           srf_engine::QOS_COMMAND);
    odom_ = create_publisher<srf_engine::msgs::Odometry>("odom");
    timer_ = create_timer(0.05, [this] { step(0.05); });
  }

 private:
  void step(double dt) {
    yaw_ += command_.angular.z * dt;
    x_ += command_.linear.x * std::cos(yaw_) * dt;
    y_ += command_.linear.x * std::sin(yaw_) * dt;
    const srf_engine::msgs::Quaternion q{0.0, 0.0, std::sin(yaw_ / 2.0), std::cos(yaw_ / 2.0)};
    tf_.send_transform({{now(), "odom"}, "base_footprint", {{x_, y_, 0.0}, q}});
    srf_engine::msgs::Odometry odom;
    odom.header = {now(), "odom"};
    odom.child_frame_id = "base_footprint";
    odom.pose.pose = {{x_, y_, 0.0}, q};
    odom.twist.twist = command_;
    odom_.publish(odom);
  }

  srf_tf::TransformBroadcaster tf_;
  srf_tf::StaticTransformBroadcaster static_tf_;
  srf_engine::Subscription<srf_engine::msgs::Twist> cmd_vel_;
  srf_engine::Publisher<srf_engine::msgs::Odometry> odom_;
  srf_engine::Timer timer_;
  srf_engine::msgs::Twist command_;  // callbacks of one node never run at the same time: no lock needed
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
};

std::atomic<bool> running{true};

}  // namespace

int main() {
  std::signal(SIGINT, [](int) { running = false; });
  std::signal(SIGTERM, [](int) { running = false; });

  StandInLidar lidar;  // declared before the app: the lidar node borrows it

  srf_engine::net::PeerNetworkOptions network;
  network.name = "my_robot";
  network.host = "0.0.0.0";  // listen here for viewers and the srf command
  network.port = 9000;
  // Security is off by default: anyone on the network may attach and send commands. Turn it on before others can reach it

  srf_engine::App app(
      [&lidar](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        // driver (lds03-srf): publishes `scan`
        nodes.push_back(std::make_unique<lds03_srf::Lds03Node>(context, lidar));
        // library node (srf-nav): the viewer's teleop (cmd_vel_teleop) → acceleration limits → cmd_vel
        nodes.push_back(std::make_unique<srf_nav::VelocitySmootherNode>(
            context, "velocity_smoother",
            std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_in_topic", std::string("cmd_vel_teleop")},
                                                   {"cmd_vel_out_topic", std::string("cmd_vel")}}));
        // your node
        nodes.push_back(std::make_unique<BaseNode>(context));
        return nodes;
      },
      network);
  if (!app.context().sensors().start()) {  // run the sensor loops (the lidar) once all nodes exist
    std::fprintf(stderr, "my_robot: a sensor failed to start\n");
    return 1;
  }

  std::printf("my_robot: listening on port 9000 — Ctrl-C to stop\n");
  std::fflush(stdout);
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}  // destroying app stops the nodes, timers and the network
CPP
```

The web viewer is a small program too, so that you choose its panels:

```bash
cat > viz.cpp <<'CPP'
// my_robot_viz: the web viewer with driving. Like srf-viz's own srf_viz_web, plus the teleop panel and W/A/S/D keys of srf-teleop.
#include <cstdio>
#include <string>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  srf_viz::web::VizWebPluginRegistry registry;
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});

  srf_engine::net::PeerNetworkOptions network;
  network.name = "my_robot_viz";
  network.trust_known_apps = true;
  network.relay = false;
  network.add_server(options.robot_host, options.robot_port, options.server_key);
  network.secret_key = options.secret_key;
  (options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config)).add_tool_network(network, false, options.security);  // security on when a key was given
  srf_engine::App app(nullptr, network);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  return web.run();
}
CPP
```

### 4. Build and run

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
./build/my_robot
```

(If the build makes the machine crawl: with the default Makefile generator `-j` alone starts every job at once — use `-j 4`.) It prints `my_robot: listening on port 9000 — Ctrl-C to stop`. In a second terminal, in the same folder:

```bash
./build/libs/srf/srf topic list
```

lists `scan` (`sensor_msgs/LaserScan`), `odom`, `tf`, `tf_static`, `cmd_vel_teleop`, `cmd_vel`, `diagnostics`, `rosout`, `parameter_events`, `srf/apps`; `./build/libs/srf/srf topic hz scan` shows about 10 Hz (Ctrl-C to stop). Then start the web viewer:

```bash
./build/my_robot_viz --server 127.0.0.1:9000 --port 8080
```

Open <http://localhost:8080/> (from a phone: add `--bind 0.0.0.0`, then open the address and enter the 6-digit PIN the terminal shows): the lidar ring (a round wall 1.5 m away) around the robot. Drive with W/A/S/D (or the Teleop panel's arrows) — the viewer publishes `cmd_vel_teleop`, the velocity smoother limits it to `cmd_vel`, and `BaseNode` turns and drives; with "follow robot" on the view follows it, so the ring stays around the robot while the `odom` frame falls behind.

### 5. Where to go next

- Real hardware: replace `StandInLidar` with `std::make_unique<lds03_srf::Lds03Device>("")`, add [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf)'s `OpenCrNode` for the wheels — [default-ws](examples/default-ws/README.md) is the smallest complete robot (OpenCR + LDS-03, SLAM, navigation, arm, Qt and web viewers) to copy from.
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
