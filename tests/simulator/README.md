English · [한국어](README_KO.md)

# simulator — tests to look at when changing the simulator

After a change in `libs/srf-simulator` this shows whether bodies · worlds · physics still behave the same. The scenes (world + robot + commands over time + judgement) are in one place only, `scenarios.hpp`, and the same ones run fast without a window (ctest) and in real time in a window.
The robot stacks (driving · SLAM) are not here: [points-map-surface](../../examples/points-map-surface/README.md) · [rgbd-slam](../../examples/rgbd-slam/README.md).

## Flow
```mermaid
flowchart LR
  sc["scenarios.hpp<br/>world · robot<br/>· commands"] --> ct["ctest<br/>no window<br/>fast"]
  sc --> win["window<br/>real time"]
  ct --> v["judgement<br/>position · tilt<br/>· joints"]
  win --> v
  v -->|passed| ok["ok<br/>(code 0)"]
  v -->|otherwise| bad["FAIL + reason<br/>(code 1)"]
```

![Simulator window: a mobile manipulator with three arms on a wheeled body, drive buttons and arm joint sliders on the right](docs/images/mobile-manipulator.png)

*`mobile_stand` in the window. The tabs on the right move the arms by hand.*

## Running
```bash
../run.sh simulator                      # all of them, without a window (ctest)
./run-simulator.sh                       # list of the scenarios
./run-simulator.sh drone_walls           # one in a window. Judges at the end and closes
./run-simulator.sh mobile_arm --hold     # keeps the window open at the end, to drive yourself
./run-simulator.sh office_stand --headless --speed 5
./run-simulator.sh mobile_stand --screenshot a.png --shot-after 3
./build.sh [tests|window|urdf|all]       # JOBS=N parallel jobs
```
An unknown name ends with code 2. The window is built only with Qt6 OpenGLWidgets (without it: ctest only).

In the window: W/A/S/D drive, Q/Z speed, Ctrl+drag moves an object (+Shift lifts, +Alt turns). With the mobile manipulator the tabs on the right have three cameras and the arm controls.

## Scenarios
| Name | s | What it checks |
|---|---|---|
| `drone_walls` | 9 | the drone passes over a low sill (10 cm) and stops before a high wall |
| `turtlebot_wall` | 8 | the turtlebot does not go through a wall or slip sideways |
| `office_stand` | 5 | the mobile manipulator does not fall over in `office.yaml` (30 × 18 m) |
| `coworking_stand` | 5 | the same in `coworking.yaml` (22 × 14 m) |
| `mobile_stand` | 5 | 6 axes in each arm, a quiet IMU, cameras that look ahead without seeing the fingers |
| `mobile_arm` | 5 | arms · grippers reach their goals |
| `mobile_drive` | 6 | drives at 0.5 m/s and turns on the spot |

ctest checks three more things: that the cameras of the generated URDF are where the body has them, that the objects of the coworking office stay still, and that dragging an object into furniture does not make it jump.
The world of a scenario (things, the robot, where it starts) is `configs/simulator/worlds/<scenario>.yaml`; edit it by hand or with `srf_simulator_editor FILE.yaml`, or try another one with `--world FILE.yaml`. A new scenario = one world file + one entry in `all()` of `scenarios.hpp`; it appears on both sides.

## Mobile manipulator
`simulator/robots/mobile_manipulator/` — a wheeled body + one UR5e (`arm_`, D435) + two UR3e (`left_` · `right_`, D405). The body built in code is the truth, and `artifacts/urdf/mobile_manipulator.urdf` is generated from it. After changing the body, run `./build.sh urdf` and then `../build/simulator/generate_mobile_manipulator_urdf` to generate it again — otherwise ctest reports the difference.

What an office needs to look real: [office-realism](docs/office-realism.md).

## Measured
2026-12-23, laptop, simulation, one ctest run. 7 scenarios and the 3 other tests passed, 16 s. Not run on a robot (Raspberry Pi).

| What | Measured | Limit |
|---|---|---|
| Camera position, URDF against body | 0.2 mm · 0.01° | 10 mm · 1.1° |
| How far objects of the coworking office moved in the first 1 s (seed 7) | 2.5 mm (a monitor settles) | 20 mm |
| In the 2 s after that | 0.0 mm | 2 mm |
