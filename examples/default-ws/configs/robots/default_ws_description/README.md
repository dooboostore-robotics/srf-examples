English · [한국어](README_KO.md)

# default_ws_description

The body model of the default-ws robot: ROBOTIS TurtleBot3 Waffle Pi + OpenMANIPULATOR-X with a RealSense D435 at the front of the chassis. The engine, the simulator, the tests and the viz read this one URDF.
This folder stands on its own: every mesh the URDF names is here, and every `package://` points to `default_ws_description`. The viz finds it through the one line in `configs/app.yaml` (`packages`).

## Where it comes from

A **deliberate copy** of the robots srf-simulator provides (`libs/srf-simulator/data/robots/`, dooboostore-robotics/srf-simulator commit `c848316`), so this robot can change without touching the others:

| Here | Copied from (`libs/srf-simulator/data/robots/`) |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` | started from ROBOTIS turtlebot3_manipulation (was `engine/description/urdf/turtlebot3_real.urdf` and the same file again under `simulator/robots/urdf/`) |
| `srdf/turtlebot3_manipulation.srdf` (link pairs that never count as a collision) | `robotis/turtlebot3_manipulation_description/srdf/`, unchanged |
| `meshes/turtlebot3_waffle_pi/` (chassis, two tires) | `robotis/turtlebot3_description/meshes/{bases,wheels}/`, unchanged |
| `meshes/open_manipulator_x/` (link1–5, two gripper palms) | `robotis/open_manipulator_x_description/meshes/`, unchanged |

If the provided robot changes, compare it with this copy and carry the change over by hand; nothing regenerates these files.

## What was changed, and why

- RealSense D435 on the front mount (`camera_joint` · `camera_*` frames · `d435_mount`) instead of the Pi camera. Both are drawn as boxes: there is no mesh for them here
- Lidar: `base_scan` is this robot's box-shaped LDS, not the stock LDS-01 cylinder
- Collision shapes are boxes and cylinders (the stock file uses the meshes), so the planner and the simulator stay fast

## Licenses

URDF and meshes of the stock parts are from ROBOTIS (turtlebot3, turtlebot3_manipulation, open_manipulator), Apache License 2.0 — https://github.com/ROBOTIS-GIT
