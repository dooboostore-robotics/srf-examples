English · [한국어](README_KO.md)

# points-map-surface — 2D and 3D maps from scans and point clouds

Robots in the simulator build a 2D map and a 3D map (`map_surface`) together, from a 2D lidar (`scan`) and the point clouds of a depth camera or 3D lidar, and drive on that map. One App and one port per robot. There is no app for a real robot — the engine uses the same driver nodes as a real one.

## Flow
```mermaid
flowchart LR
  cam["camera"] --> rec["3D recon-<br/>struction"]
  lds["2D lidar"] -->|scan| carto["cartographer"]
  rec -->|points| carto
  odom["wheels · IMU<br/>(EKF)"] -->|odom| carto
  carto -->|map| nav["navigation<br/>(srf-nav)"]
  nav -->|cmd_vel| odom
  carto -->|map| viz["web Viz"]
  rec -->|map_surface| viz
```

![3D tab of the web viewer: a drone above a simulated town, and the 3D map its depth camera has seen, drawn as coloured points: road, crossing, brick house](docs/images/drone-town-3d.jpg)

*`--robots drone1:drone --world town`: a 3D map made with the drone's depth camera alone (simulation, starting place).*

## Running
```bash
./run-simulator-vizweb.sh                         # simulator window + web → http://localhost:8080/
./run-simulator-vizweb.sh --robot drone-lidar     # with a drone the web controls are for drones too
./run-simulator.sh --world arena                  # simulator only (port 9000)
./run-simulator.sh --robots "t1:turtlebot,t2:turtlebot@1.5;0;3.14,d1:drone@0;1.5"   # name:kind@x;y;yaw. Ports 9000, 9001, …
./run-viz-web.sh                                  # web only. SERVER=host:port WEB_PORT=8080, --drone for a drone
./tests/sim.sh                                          # automatic check without a window (below)
./stop-simulator.sh ; ./stop-viz-web.sh
./run-tests.sh                                   # ctest
./build.sh [simulator|viz-web|tests|all]          # JOBS=N parallel jobs
```
Mapping starts at once: drive, and the map grows. Saving in the Map panel writes `map.yaml` · `map.pgm` · `surface.ply` into `artifacts/maps` (change it with `MAPS=folder`. Several robots share the folder, so give the maps different names).

## Robots (`--robot`)
| Kind | Sensors | Used for the 2D map |
|---|---|---|
| `turtlebot` (default) | 2D lidar + front camera | scan + points |
| `turtlebot-camera` | front camera | points (no collision_monitor) |
| `turtlebot-manipulator` | 2D lidar + wrist camera (arm sliders) | scan + points |
| `drone` | camera tilted down | points |
| `drone-lidar` | 3D lidar (`lidar/points`) + camera | lidar/points |

## Options
| Option | Default | Meaning |
|---|---|---|
| `--world room\|town\|arena\|FILE.yaml` | room (town with drones only) | world file in `configs/worlds`: the things, the robot and its start (edit with `srf_simulator_editor FILE.yaml --package points_map_surface_description=engine/description/points_map_surface_description`). brick room 5 × 4 m · town 12 × 12 m · acrylic maze 4.8 × 4.4 m |
| `--altitude` | 0.3 (town 1.0) | height at which the drone flies (m) |
| `--points-topic` | by robot | point cloud input of cartographer. `""` = lidar only (for comparing) |
| `--points-min-height` · `--points-max-height` | 0.05 · 0.5 (drones in town 0.2 · 3.0) | height band that becomes an obstacle of the 2D map (m) |
| `--seed` · `--no-noise` | 42 · noise on | sensor noise |
| `--speed` | 1 | speed factor |
| `--headless` · `--screenshot F.png` | – | without a window · the window as a picture |

## Automatic check (`./tests/sim.sh`)
Starts the simulator, connects from another process and drives like a real robot. It checks: that points · map_surface · map arrive, that the distance and angle moved are within 5 cm · 3° of the truth, saving · unloading · loading the map again, that `navigate_to_pose` stops within 0.3 m of the goal, and that a drone keeps its height within 20 cm.
`SIM_ROBOT=drone-lidar ./tests/sim.sh` for another robot, `POINTS_TOPIC= ./tests/sim.sh` for lidar only; `KEEP=1` keeps the map.

## Layout
engine/ (driver nodes + robot stack, robot descriptions) · simulator/ (worlds · one file per robot · 3D lidar) · viz/web/ · configs/ (web configuration, gripper mask) · tests/points_map_surface.cpp (ctest) · tests/sim_check.cpp (automatic check).

## Measured
2026-12-23, laptop, generated scans · clouds, one ctest run: 2 passed, 9.4 s (builds the map and keeps its place with scan + points, and with points alone).
The result of `./tests/sim.sh` and the map error of each robot are left out, because no record was kept. Not measured on a real robot.
