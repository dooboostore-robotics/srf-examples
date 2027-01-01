English · [한국어](README_KO.md)

# multi-control-ws

**Several robots, one screen.** Drive them, copy their maps and send them on their way from one web page. [See it on the site](https://dooboostore-robotics.github.io/package/srf-examples).

![Four small robots driving around in one walled arena](docs/images/front/hero.gif)

*Four robots in one arena. Simulation, 2.4 times real speed.*

| One floor plan for all | They take turns | Start here |
|---|---|---|
| Copy a map from one robot to the others, and they all stand on the same plan. | The server gives out the goals and lets one robot at a time through a shared spot. How late they were: [Measured](#measured). | [Starting](#starting) puts two robots into one simulator. No numbers from real robots yet. |

## What is inside

A workspace that controls several robots (2 for now) from one viz-web (server) on the laptop. The layout is the same as recycling-ws · points-map-surface (`engine/` · `simulator/` · `viz/web` · run scripts).

- **Robot name = app name = host name** (`$HOSTNAME`; when two are the same, `SRF_ROBOT_NAME` / `--name`). Topic names stay as they are, and the viz separates subscriptions and commands by app name (`net::app_named`).
- The robots connect to the viz server (`SRF_VIZ_SERVER=<PC>:9100`, the robot's `run.sh`). The robot side also waits on 9000.

## Flow

```mermaid
flowchart LR
    U["browser<br/>phone"] -- ":8080" --> V["central server<br/>viz-web :9100"]
    A["robot 1<br/>App"] -- "connects" --> V
    B["robot 2<br/>App"] -- "connects" --> V
    V -- "commands, only to<br/>the chosen robots" --> A
    V -. "map copy" .-> B
    V --- F["dispatch · traffic<br/>fleet"]
```

The robots are not connected to each other, and the central server does not pass one robot's topics on to another (`relay = false`).

## Starting

```
./run-simulators.sh        # one simulator with robot1 :9000 · robot2 :9001 (one world, a window: `configs/worlds/room.yaml`) — other robots with ROBOTS="t1:turtlebot,d1:drone@0;1.5" PORT0=9200, no window with --headless
./run-viz-web.sh           # http://localhost:8080/  (robots connect to :9100). To see it from a phone too: BIND=0.0.0.0 ./run-viz-web.sh → the address and a 6-digit PIN appear in the terminal
SERVERS="127.0.0.1:9000 127.0.0.1:9001" ./run-viz-qt.sh    # desktop (Qt), terminal: ./run-viz-tui.sh. These connect to the robots directly
./stop-simulator.sh
```

![Simulator window: a robot with an arm and one with a camera in the same room](docs/images/simulator.jpg)

Starting the simulator directly: give a list of robots (`name:kind[@x;y;yaw]`, separated by commas) and **several of them enter one world**. Each robot has its own App (app name = robot name, ports count up from `--port`), so the viz sees them like several real robots, and the robots bump into each other and appear in each other's lidar and camera.

```
SRF_VIZ_SERVER=127.0.0.1:9100 ./build/multi_control_simulator --robots "t1:turtlebot,t2:turtlebot-manipulator@1.5;0;3.14,d1:drone@0;1.5" --port 9000
```

Choosing a robot in the menu above the truth view sends following (F) · lidar points (L) · keyboard driving (WASD, for a drone also U/O · I/K) to that robot. Tabs on the right = camera (`D435 <name>`) · arm of each robot.
Kinds: `turtlebot` · `turtlebot-camera` · `turtlebot-manipulator` · `drone` · `drone-lidar`. A single robot can also be started with `--robot kind --name name`.

**World files**: `configs/worlds/room.yaml` · `arena.yaml` · `town.yaml` hold the things in the world, the robots and where they start. Without `--robots` the robots of the file are used (in `room`: robot1 and robot2). Change the file, save it and start again: that is what appears. Edit it by hand, or with the editor, where things are dragged (built with `srf-simulator`).

```bash
srf_simulator_editor configs/worlds/room.yaml --package multi_control_description=engine/description/multi_control_description
```

`--world room|town|arena|FILE.yaml` (room; town when `--robots` has only drones; arena = the arena of lessons 20 · 21) · `--port` · `--artifacts` (default `artifacts` — `<name>/` below it for each robot, maps in `<name>/maps`. The central viz server (App name `viz`) uses `artifacts/viz`).

### Adding a phone · Raspberry Pi camera (simulator)

`--config configs/app-devices.yaml` adds devices to the robots. Without it nothing is added. Which robot gets what is written in [configs/simulator_devices.yaml](configs/simulator_devices.yaml) (example: robot1 = iPhone + picam, robot2 = Android).

```
./run-simulators.sh --config configs/app-devices.yaml
```

- A fake phone sends with the same protocol as the phone app, and the real driver nodes (iphone-srf `sensor_stream` · android-srf `sensor_server`) receive it and publish `imu/data`. The picam is `camera/image_raw/compressed`. The angle of the phone is the fixed TF `phone_link`.
- The phone's IMU does not go into the EKF yet (the OpenCR's `imu` does).
- Web · Qt have main tabs for iPhone · Android · Picam (live graphs · video) and panels on the right (state · settings); in the terminal viz, `y` · `x` · `e` show the values and switch each topic on and off. The phone's position (`gps/fix`) comes only after it is switched on. A missing device shows "no data", like the LDS-03.
- Not in the real robots (the recycling-ws engine) yet.

## Keys

Security is off for now, during development (`network.security: false` in app.yaml, `--security off` for the simulator): anyone can connect. The robot and the viz need the same value to connect to each other. Not written means off too. When it is on (`true`), it works like this.

Every App has its own key pair. An App with security on handles only what was verified with a name and public key in its `network.clients` list (topics · subscriptions · services · actions · parameters, also when it comes through another App). With an empty list nobody can connect. The connection is encrypted.

- Making a key (on the machine that uses it): `mkdir -p secrets && srf key new secrets/pak.key` → write the public key it prints (`mC4v…8Xs=`) into the other side's config. Never move the secret key file. `deploy-pi.sh` sends the PC's config folder to the robot, so do not keep it there.
- The viz (`artifacts/viz/configs/app.yaml`): `secret_key_file`, the list `clients` of the robots that connect to it, and `apps`, the public keys it uses to command those robots. The file has an example in its comments.
- A robot (`artifacts/<robot>/configs/app.yaml`): `secret_key_file`, the public keys of the viz and the PC in `clients`, and `{host: <PC>, port: 9100, public_key: <the viz's public key>}` in `servers` (with the same address as `SRF_VIZ_SERVER` in run.sh there is only one connection).
- What this does not stop yet: an App in the middle reading or changing camera images and point clouds. [More](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md#5-security)

## Settings of the real robots

The robot engine (recycling-ws `srf_recycling_ws_real`, put there by `./deploy-pi.sh <robot>`) reads the file that the robot's `run.sh` passes with `--config artifacts/<robot>/configs/app.yaml` (`srf_engine::AppConfig::load` — the engine does not look for it by itself). app.yaml is a list of settings files (`configs: {realsense: ./realsense.yaml}`, paths relative to app.yaml). The engine reads that file with `app.config("realsense")` and uses it for the camera. Common values (424x240 · 30 fps · 10 Hz publishing …) are in `configs/realsense.yaml`; a robot's file takes them with `extends: ../../../configs/realsense.yaml` and holds only the serial number. `--camera-*` on the command line and environment variables win over the file. `packages` in app.yaml says where the `package://` meshes are that cartographer uses to filter out the robot's own body. The viz on the PC (`run-viz-web.sh` · `run-viz-qt.sh`) finds the URDF meshes with `--config artifacts/viz/configs/app.yaml` (web: `/package/<package>/<path>`). turtle11 has no camera, so it has no settings.

## What the viz shows

The robots that receive commands are chosen in one place, **Targets** at the top right. ☑ target = the robots that receive teleop · stop · SLAM · map load together, ★ reference = the one that the view · following · goals · map saving go to.

![2D map: four robots on a mission on one map. App table · base map · Fleet panel](docs/images/multi-2d.png)

| Where | What |
|---|---|
| **Apps** tab (srf-viz) | Every App "name#id" · connection · delay · confirmed by a key or open to anyone (`checks keys` / `open to anyone`), `Find apps`. For each robot `Target` · `★ Reference` · `2D` / `3D` · `Draw`. Click an App for its topics · services |
| **2D map** · **3D map** tabs, bottom left | **App table**: rows = robots ("All" at the top), columns = TF · Scan · Points · model · Plan · Local · Trail · markers. Below the name = the map that robot sees now |
| 2D map · 3D map, bottom right | **Floor map**: choose one map and lay the robots that are switched on over it. "Common" = robots with the same map (same origin · id) in one line |
| **SLAM** panel | SLAM on/off for all targets · its state · the setup in use · collision monitor |
| **Map** panel | Load · unload · save · delete maps. Map list of the reference robot (`name · origin/id`). `Copy a map from another robot` → a popup |
| **Map markers · zones** panel | Markers · zones of the reference robot (place · edit · save). In 2D · 3D each robot's own are drawn |
| **Teleop** panel | The same command to all targets. The stop-all button goes to every connected robot |
| **Fleet · mission** panel (web · Qt) | Dispatch and traffic ([below](#mission-dispatch-and-traffic)) |
| **RTS** panel · **Group** panel | Choose several robots on the 2D map and send them with a right click ([below](#driving-several-robots-rts)) |

![3D map: the same mission, the 3D surface and the path each robot built up](docs/images/multi-3d.png)

- **Choosing the base map**: when a robot has loaded that map and uses it, that robot's map (live) is shown; when nobody uses it, the saved map (`map.pgm`) is fetched and drawn (2D cells only).
- Everything chosen (targets · table cells · base map · camera) stays in the address: after a refresh, or in another browser with that address, the view is the same.

### Copying maps, and the map id

![Copying a map from another robot](docs/images/map-copy.png)

- Every map has an **origin** and an **id** (`map.id`). When it is first made, `origin = id`; a copy inherits the origin, and editing or saving the map again changes only the id. Maps whose origin and id are both the same count as "the same map".
- The viz on the PC reads the files from one robot (`get_map_file`) and writes them to the other (`put_map_file`).
- To use a copy: `Copy and use` (load → localization after copying), or `Copy only` and then load it from the list.

### Driving several robots (RTS)

Turn on `RTS` above the 2D map. The robots must be on the same map.

| Mouse · key | What |
|---|---|
| Left click · left drag | Choose a robot · the robots in the box (Shift adds or takes out) |
| Right click · right drag | The chosen robots gather around that point, 0.6 m apart, in free cells of the map · drag = the direction they face |
| Shift + right click | Add a stop on the way |
| `S` · `Esc` | Stop the chosen · stop every RTS goal and the mission |
| Shift + 1–9 · 1–9 | Save a group · choose it. The Group panel does the same, and every page shows the same groups (topic `group`) |

- The nodes are `viz/nodes/rts` (goals, places to gather) and `viz/nodes/group`. Each robot drives there on its own with `navigate_to_pose`: the vertices and shared sections of the mission are not looked at.
- A robot that a mission drives is refused. A robot sent off the graph gives its vertex back, and takes one again when it stops within 0.25 m of a free vertex.

## Mission: dispatch and traffic

Two nodes in the central server (viz-web) drive four robots with the graph and the mission in `artifacts/viz/fleet/`. Without that folder it starts without fleet control.

```mermaid
sequenceDiagram
    participant U as Fleet panel
    participant D as dispatch
    participant T as traffic
    participant R as robot
    R->>D: connected
    D->>R: shared map · start position, load_map
    alt the map could not be put in
        D-->>U: error, again after a while
    else
        D-->>U: ready
    end
    U->>D: start (keep / reassign, handoff seconds)
    D->>T: order: robot to destination
    loop every vertex
        T->>T: wait until the next vertex ·<br/>shared section is free
        T->>R: navigate_to_pose
        R-->>T: arrived, on failure again after 1 s
    end
    T-->>D: arrived
    D->>D: runs/time/result.json
```

- E-STOP on one robot of the mission ends the whole mission, and also the way to the start positions: the other robots stop driving too (they are not locked), and the reset starts nothing. Start it again yourself.
- There is one dispatcher, in viz-web. The panel in Qt calls its services (`dispatcher/status` · `plan` · `run` · `go_home` · `stop`), so attach Qt to viz-web too: `SERVERS="127.0.0.1:9000 127.0.0.1:9001 127.0.0.1:9002 127.0.0.1:9003 127.0.0.1:9100" ./run-viz-qt.sh`. A mission started in one shows in the other. Any App attached to viz-web can call these services: switch security on to prevent it.
- Dispatch (`viz/nodes/dispatcher`): `keep` = the first owner stays, `reassign` = J17 goes to the robot that finishes earliest.
- Traffic (`viz/nodes/traffic_scheduler`): vertices and shared sections (C · E · D · W) are used by one robot at a time.
- A robot that disconnects during a mission ends the sending of orders; robots on their way finish theirs. Its last vertex, the vertex it was driving to and its shared sections stay closed, because it still stands there or drives on to its last goal. The others wait in front of it; no way around is searched.
  - Only the connection was lost: it is ready again where it is, without a new map, and starts nothing by itself. `Go home` takes it from there.
  - Its program was started again: it gets the map and counts as standing at its start, so put it there first.
  - It was carried away and stays off: its place opens when `./run-viz-web.sh` is started again.
- Simulation: start `./run-viz-web.sh`, then `./run-mission.sh` puts four robots at their start positions with the names in `mission.json` (`pak` · `pa23` · `sikpi` · `turtle11`). With other names the dispatcher does not recognize the robots.

## Measured

Simulation on a laptop, 2026-12-24, once each, on a computer that was also doing other work. **Not measured on real robots yet**, nor is the CPU load of the central server.

| | |
|---|---|
| One robot connects and drives to a goal 0.8 m ahead ([tests/smoke](../../tests/smoke)) | Drove 0.61 m, arrived 0.20 m from the goal. 838 wall cells in the saved map |
| Mission (four robots, arena, `reassign`, handoff 3 s) | All four arrived, the last after 35.7 s. **The plan said 27.3 s**: each robot was 8–11 s late |
| What one robot sends to the central server (momentary values from the Apps tab, only `pak` has a depth camera) | 0.25–0.32 MB/s with only the Apps tab open, 0.53–0.75 MB/s in the 2D · 3D map with all four drawn |

## Known limits

- The origin of each robot's SLAM `map` is where it started, so the maps of **robots that are doing SLAM** differ and do not line up when overlaid. Positions agree only between robots that loaded the same map and localize in it (markers too).
- A saved map that was fetched is drawn in 2D only (no 3D surface). Whether localization continues from `slam_state.bin` after copying was seen only in the simulator.
- The Qt · terminal viz can also choose several robots, and Qt can copy maps. The Fleet panel is in the web and in Qt, not in the terminal viz.

## Progress
- [x] Workspace skeleton: build · 2 simulated robots · app names
- [x] `publish(to)` (srf-engine): commands to one app only
- [x] viz-web: finding robots · connecting while running · state per robot · choosing robots (targets) · initialpose
- [x] 2D map · 3D map: robot table (overlays per robot) · base map · common map
- [x] Map copy · map origin / id · markers per robot
- [x] Qt · terminal viz (the Fleet panel is in the web · Qt)
- [x] Dispatch · traffic (simulator)
- [ ] Check the new engine (marker node) on the real robots (pak · pa23)
