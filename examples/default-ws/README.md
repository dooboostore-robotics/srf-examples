English · [한국어](README_KO.md)

# default-ws — real TurtleBot3 in C++ (SRF)

A C++ workspace for a TurtleBot3 Waffle Pi with an OpenMANIPULATOR-X arm and a RealSense D435.
The Raspberry Pi runs the robot engine. OpenCR drives the wheels and LDS-03 is the lidar.
A PC runs the viewers, which connect to the robot on port 9000.
The same engine also runs in [srf-simulator](../../libs/srf-simulator/README.md) on the PC.

```mermaid
flowchart LR
    subgraph Pi["Raspberry Pi: srf_default_ws_real"]
        HW["OpenCR · LDS-03 · D435"] --> E["engine: sensors · control · nav2 · MoveIt"]
    end
    E -- "PeerNetwork :9000" --> V1["Qt viewer"]
    E -- "PeerNetwork :9000" --> V2["web viewer :8080"]
    E -- "PeerNetwork :9000" --> V3["terminal viewer"]
```

## Layout

```text
default-ws/
├── real/main.cpp            # robot entry point (Pi)
├── engine/                  # shared robot stack, used by real and simulator
│   ├── engine.cpp/.hpp      # assembles control, sensors, nav2, MoveIt
│   ├── nodes/               # one folder per node (robot_status, rl_nav, llm_input, ...)
│   ├── policy/              # ONNX Runtime policy and model catalog
│   └── description/         # this app's copy of the URDF and meshes
├── simulator/               # PC only: main.cpp, panels/, robots/
├── viz/
│   ├── qt/                  # Qt viewer + project plugins (plugins/)
│   ├── web/                 # web viewer gateway + project JS plugins (www/plugins/)
│   └── tui/                 # terminal viewer
├── configs/
│   ├── app.yaml             # viewer settings: package:// paths and network security
│   ├── robots/              # turtlebot.yaml (its URDF · wheels · motors · sensors · arm)
│   └── worlds/maze.yaml     # simulator world
├── firmware/pak/            # OpenCR firmware (a copy of the one the driver expects)
├── tests/                   # app tests (driver tests live in each driver repo)
├── tools/                   # AI sidecars (LLM, VLM, VLA) and learning scripts
├── artifacts/srf_default_ws/  # App files: maps/ and models/
└── docs/                    # notes on the AI, navigation and simulator parts
```

## Build

```bash
./build.sh                 # Pi: real + tools · PC: real + tools + simulator + viz-qt + viz-web
./build.sh real            # srf_default_ws_real only
./build.sh simulator       # PC only, needs Qt6
./build.sh tests           # all test binaries
./build.sh viz-qt          # PC only, needs Qt6
./build.sh viz-web         # PC only
./build.sh viz-tui         # terminal viewer, also on the Pi
./build.sh tools           # the srf command → $SRF_BUILD_DIR/srf
```

| Variable | Meaning |
|---|---|
| `SRF_DEFAULT_WS_JOBS` | parallel build jobs (default: 2 on ARM, all cores otherwise) |
| `SRF_DEFAULT_WS_PULL=1` | run `git pull --ff-only` and update the submodules first |

Build folders: `build/` on Linux, `build-mac/` on macOS (see `paths.sh`).
The Pi builds the robot and the `srf` command. The Qt and web viewers are built on the PC.

## Run the robot (Pi)

```bash
./run-real.sh                # build, then start idle; start SLAM from the viewer
./run-real.sh --slam         # build, then start SLAM (mapping) at once
./stop-real.sh               # SIGINT, then SIGKILL after 5 s
```

- The log prints the address to connect to: `[srf_default_ws] peer: <ip>:9000`.
- Port: `SRF_DEFAULT_WS_SERVER_PORT` (default 9000). `0` turns the network off.
- Devices: `OPENCR_PORT` (default `/dev/opencr`) and `LIDAR_PORT` (default: auto).
- Keep the OpenCR still for 2 seconds after power-on. The IMU measures its bias then.
- The firmware stops the wheels when it gets no `C` line for 500 ms. The app also sends 0 when `cmd_vel` is silent for 0.5 s.

Main options (`./build/srf_default_ws_real --help` prints all of them):

| Option | Meaning |
|---|---|
| `--slam` | start mapping at once (otherwise idle) |
| `--record FILE.mcap` | record all topics of the robot to one MCAP file |
| `--maps DIR` | map folder (default: `artifacts/srf_default_ws/maps/`) |
| `--config APP_YAML` | read the network keys and the list of allowed clients |
| `--no-lidar` · `--no-camera` | turn a device off |
| `--camera-rate` · `--camera-depth-rate` | image rates (defaults 5 Hz and 2 Hz) |
| `--ros2` · `--ros2-namespace NS` | ROS 2 bridge, only in a build with `SRF_DEFAULT_WS_WITH_ROS2=ON` |
| `--no-announce` | do not announce the robot on UDP 9099 |

Other settings are environment variables. See the top of `real/main.cpp` (the `usage()` text).

The RealSense is used when `librealsense2` is found at build time. See [realsense-srf](../../libs/realsense-srf/README.md).

### Security

Without `network.security: true` in `configs/app.yaml`, anyone on the network can connect and send commands.
Only run it on a LAN you trust, and do not open port 9000 to the internet.
To turn security on, see [peer-network §5](../../libs/srf-engine/docs/peer-network.md#5-security).

## Viewers (PC)

```bash
./run-viz-qt.sh                                   # Qt viewer, Map tab, connects to pak.local:9000
SRF_DEFAULT_WS_VIZ_HOST=10.2.150.135 ./run-viz-qt.sh
./run-viz-qt.sh --screenshot /tmp/viz.png --duration 3
./run-viz-web.sh                                  # http://localhost:8080/
SRF_DEFAULT_WS_VIZ_WEB_BIND=0.0.0.0 ./run-viz-web.sh   # other devices too: enter the 6-digit PIN
./run-viz-tui.sh                                  # terminal viewer, works over SSH
./stop-viz-web.sh
```

| Variable | Default |
|---|---|
| `SRF_DEFAULT_WS_VIZ_HOST` | `pak.local` |
| `SRF_DEFAULT_WS_VIZ_PORT` | `9000` |
| `SRF_DEFAULT_WS_VIZ_FIXED_FRAME` (Qt) | `map` |
| `SRF_DEFAULT_WS_VIZ_TAB` (Qt) | `map` (`3d`, `moveit`, `project` also work) |
| `SRF_DEFAULT_WS_VIZ_PLUGINS` (Qt) | `project_panel,slam,maps,navigation,moveit,rl_nav,opencr,lds03,realsense,camera` |
| `SRF_DEFAULT_WS_VIZ_WEB_PORT` | `8080` |
| `SRF_DEFAULT_WS_VIZ_WEB_BIND` | `127.0.0.1` (this PC only) |

- Teleop: `W` `A` `S` `D` or the arrow keys. `Q` and `Z` change the speed. `run-viz-qt.sh` passes `--manual`, which turns on teleop and the manipulator panel.
- `--moveit` or `--no-moveit` (Qt) turns the MoveIt panel on or off.
- The plugin code lives in `viz/qt/plugins/` and `viz/web/www/plugins/`. How to add a plugin is in [srf-viz](../../libs/srf-viz/README.md).
- Web viewer details: [srf-viz web docs](../../libs/srf-viz/docs/web.md).

## Simulator (PC)

```bash
./run-simulator.sh                         # Qt truth view + robot stack, port 9000
./run-simulator.sh --pucks 10 --no-noise   # pucks in the world, no sensor noise
./run-simulator.sh --slam                  # SLAM mapping mode
./run-simulator.sh --duration 5            # stop after 5 s
./run-simulator-vizweb.sh                  # simulator + web viewer (http://localhost:8080/)
./run-simulator-vizqt.sh                   # simulator + Qt viewer
./stop-simulator.sh
```

- Options: `--world FILE.yaml` (default `configs/simulator/worlds/maze.yaml`), `--pucks`, `--seed`, `--no-noise`, `--slam`, `--arm` (on by default), `--config`, `--duration`.
- The robot (its URDF and how it moves) is in `configs/simulator/robots/turtlebot.yaml`.
- Edit the world by hand, or in the world editor: `srf_simulator_editor configs/simulator/worlds/maze.yaml --package default_ws_description=configs/robots/default_ws_description`.
- The simulator has no `--record` option. Record from the robot, or use [srf bag](../../libs/srf/docs/bag.md).

## Other parts

| Topic | Read |
|---|---|
| Arm (MoveIt, pick, manual joints) | [manipulator.md](docs/manipulator.md) |
| Navigation (nav2, drive, multi goal, hide, approach) | [nav.md](docs/nav.md) |
| RL navigation (ONNX Runtime, fallback controllers) | [onnxruntime.md](docs/onnxruntime.md) |
| Natural-language commands (90 rules) | [commands.md](docs/commands.md) |
| LLM intent router | [llm.md](docs/llm.md) |
| Vision question and answer (VLM) | [vlm.md](docs/vlm.md) |
| Learned arm policy (VLA) | [vla.md](docs/vla.md) |
| Buzzer and melodies | [buzzer.md](docs/buzzer.md) |
| Simulator details | [simulator.md](docs/simulator.md) |
| Index of the AI parts | [docs/README.md](docs/README.md) |

The AI sidecars (VLA on 8765, VLM on 8766, LLM gateway on 8767) run on the PC with `tools/ai-sidecars.sh start|status|stop`.

## Firmware

`firmware/pak/turtlebot_opencr/turtlebot_opencr.ino` is the OpenCR firmware. It is a copy of the one the [opencr-srf](../../libs/opencr-srf/README.md) driver expects. The protocol is in [firmware/pak/README.md](firmware/pak/README.md).

## Tests

```bash
./run-tests.sh      # builds with build.sh tests, then runs the app tests
```

The tests run without hardware. They cover the OpenCR and LDS-03 protocols, the map server and map saver, the control odometry, the MoveIt planning chain, and the RL model catalog. Driver tests live in each driver repo.

## Not done yet

- Full MoveIt 2 (OMPL planning scene and collision world). Today the app uses its own URDF chain planner.
- Passing parameters, services and actions over the network. No rosbag support.
- Cartographer global loop search. Loop candidates are searched only around the estimated pose (±0.6 m, ±20°).
