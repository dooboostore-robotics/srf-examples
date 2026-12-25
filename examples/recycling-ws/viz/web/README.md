English · [한국어](README_KO.md)

# Web Viz — view and control the robot from a browser

Goal: view and command the robot (real pak or simulator) **from a single browser**. No GUI programs are installed on the Pi.
On the PC, a gateway (`srf_recycling_ws_viz_web`) connects to the robot's SRF server (TCP 9000), and the browser connects to this gateway over HTTP + WebSocket.

```text
browser ──HTTP/WebSocket (:8080, /ws)── srf_recycling_ws_viz_web (PC) ──SRF (TCP :9000)── robot engine (pak) / simulator
```

Why: robot topics are SRF binary frames that a browser cannot read directly. The gateway relays topics (frames passed through unchanged over WebSocket),
and its RPCs handle the srf service and action calls the browser cannot make. The gateway core is srf-viz's `srf_viz::web` (`../../libs/srf-viz/src/web/`);
this folder only adds the **plugins and RPCs** specific to the recycling robot.

## Running

```bash
./run-viz-web.sh                      # builds (./build.sh viz-web), attaches to pak.local:9000, serves http://localhost:8080/
SRF_RECYCLING_WS_VIZ_HOST=192.0.2.203 ./run-viz-web.sh
./stop-viz-web.sh                     # sends INT to the srf_recycling_ws_viz_web process → KILL after 3 s
```

| Environment variable (`run-viz-web.sh`) | Default | Meaning |
|---|---|---|
| `SRF_RECYCLING_WS_VIZ_HOST` | `pak.local` | Robot address |
| `SRF_RECYCLING_WS_VIZ_PORT` | `9000` | Robot SRF port |
| `SRF_RECYCLING_WS_VIZ_WEB_PORT` | `8080` | Port the browser connects to |
| `SRF_RECYCLING_WS_VIZ_PEER_PORT` | `9100` | Port where PC programs (`object-detector`, `run-cartographer.sh`) and robots connect to this gateway (0 = off) |
| `SRF_RECYCLING_WS_VIZ_WEB_BIND` | `0.0.0.0` | Bind address (reachable from other devices on the same network) |

Remaining arguments are passed to the binary. Binary arguments: `--server HOST:PORT` · `--port` · `--bind` · `--peer-port` · `--config APP_YAML` · `--security on|off` · `--key-file FILE` · `--server-key KEY` (the public key of a robot that accepts only listed Apps) · `--www DIR`.
Binary location: `$SRF_BUILD_DIR/viz/web/srf_recycling_ws_viz_web` (Linux `../../libs/srf/build/…`, macOS `../../libs/srf/build-mac/…` — `paths.sh`).

With the simulator: `./run-simulator-vizweb.sh` (simulator :9000 + web :8080, log `/tmp/srf_recycling_ws_simulator_vizweb.log`);
with the detection server as well: `./run-simulator-vizweb-ai.sh` (stop with `./stop-simulator-vizweb-ai.sh`). `./stop-simulator.sh` also stops the web Viz.

## Files

| File | What it does |
|---|---|
| `viz/web/main.cpp` | Plugin registration · relayed topics · RPCs (below) |
| `viz/web/CMakeLists.txt` | Hooks into the srf build via `-DSRF_VIZ_WEB_PROJECT_DIR=<this folder>` (`build_viz_web` in `build.sh`) |
| `viz/web/www/plugins/*.js` | Project plugins. Looked up before the srf core `www` |

## Screen — center tabs (views)

| Tab | Source | What it does |
|---|---|---|
| Map · 3D | srf-viz (`app.js`) | 2D map · 3D scene (robot · laser · path …) |
| Map Editor | srf-nav `mapeditor` | Paint map cells · save |
| **Camera** | (realsense-srf) | Wrist D435 color · depth · point cloud — the [realsense-srf](https://github.com/dooboostore-robotics/realsense-srf) web plugin's Camera tab |
| **MoveIt** | `moveit.js` | Set the arm target pose by dragging |
| **미션-마커** (Mission markers) | `mission.js` | Place bin areas, approach spots, start point (`robot_home`), cells, gates and search points on the map and save them to the map's `markers`; cell path planning, preview and move |

## Screen — right-hand panels

| Panel | Source | What it does |
|---|---|---|
| SLAM | srf-nav `slam` | Build a map · collision monitor |
| Map | srf-map `maps` | Load · save · delete · copy saved maps |
| Navigation | srf-nav `navigation` | Send goals · cancel |
| Teleop | srf-teleop `teleop` | Manual driving |
| Diagnostics · Apps | srf-viz `diagnostics` · `apps` | Diagnostic items · connected apps |
| TF · Odometry | srf-tf `tf` · srf-localization `odometry` | Frame tree · wheel odometry |
| 지도 마커 · 구역 (Map markers · zones) | srf-map `markers` | Edit markers and zones |
| 스케줄 (Schedule) | srf-scheduler `scheduler` | Action goals at set times |
| Resources | srf-system-agent `resources` | CPU · RAM · temperature, etc. |
| *OpenCR* | `../../libs/opencr-srf/viz/web` | Board status (`diagnostics` "OpenCR"): battery (3S 9.6–12.6 V, rough %) · wheel temperature and current · last error · link counters · uptime, buzzer Beep |
| *LDS-03* | `../../libs/lds03-srf/viz/web` | Lidar status (`diagnostics` "LDS-03"): scans · bad packets · scan age, polar plot of the latest `scan` |
| *RealSense* | `../../libs/realsense-srf/viz/web` | Camera status (`diagnostics` "RealSense D435"): color / depth fps and frame age · frame counts · serial · firmware; wrist depth processing (`depth_processor`): one toggle per step (mask, range, floor fit, body, gap filling) and this frame's floor correction and filled pixels |
| **MoveIt** | `moveit.js` | HOME · STOW presets, Plan · Execute · Cancel, planner and controller selection, trajectory scrubbing (`moveit/*` RPCs) |
| **Manipulator** | `manipulator.js` | Joint sliders (joint1–4 · gripper), torque for all or per joint, E-STOP, pose presets, copy current values, record an arm moved by hand (one line every 0.1 s) |
| **분리수거** (Recycling) | `recycle.js` | Recycle · stop · stop and return to start, mission policy selection (`recycle/policies`), handling of VLA failures, detection view, status (`recycle/status`), detection and VLA lines |
| **미션** (Mission) | `mission.js` | Skill list, status and resources in use (`skills/status`), run a single skill (`recycle/start {skill}`) · stop (`skills/stop`) |
| **VLA** | `vla.js` | Grasp method (script · VLA server; cloude-ai is still listed but picks by script) · server and model selection (`vla_pilot/model`), last result · requests · stats |

Bold entries are this folder's plugins (`registry.add` in `main.cpp`). *Italic* entries are the hardware drivers' panels: `main.cpp` calls each driver's `register_web_plugin(registry)`, `CMakeLists.txt` adds the driver's `viz/` folder, and the plugin's `configure()` serves the driver's own `viz/web/www` (see the driver README "Viewer plugins"). The other panels come from the `viz/web` folder of the library named in the table (for example `srf_nav::viz::register_web_plugins`).

## What the gateway does (`main.cpp`)

Relayed topics (in addition to the core default topics): `arm_status` · `map_name` · `moveit_status` · `moveit_state` · `moveit_target_pose` · `moveit_arm` · `moveit_path` ·
`recycle/status` · `object_detector/seen` · `vla_pilot/status` · `recycling/truth` (simulator ground truth) · `camera/color/image_raw` · `camera/depth/image_rect_raw`.

RPCs (browser → gateway → robot service or action):

| RPC | Robot side |
|---|---|
| `moveit/send_goal` · `moveit/cancel` · `moveit/scrub` | MoveIt action · `move_group/scrub` service |
| `arm/set_torque` · `arm/set_torque_joints` · `arm/stop` · `arm/reset` · `buzzer` | Services of the same name |
| `recycle/start` | Goal to the `recycle` action (command sentence or `{skill, …}`) |
| `recycle/stop` | Trigger service |
| `nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` · `recycle/policies` · `skills/stop` · `vla_pilot/model` | Services exchanging JSON text |

The web Viz never connects to the AI servers (detector · VLA) directly. The nodes measure server status and stats and publish them on `*/status` topics.
