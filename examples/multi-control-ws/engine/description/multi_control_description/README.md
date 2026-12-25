English · [한국어](README_KO.md)

# multi_control_description

The robots this app simulates: TurtleBot3 Waffle Pi, the recycling-ws robot (pak and pa23: Waffle Pi + OpenMANIPULATOR-X + wrist D435 + front Pi camera), and a drone.
This folder stands on its own: every mesh the URDF names is here, and every `package://` points to `multi_control_description`. The viz finds it through the one line in `artifacts/viz/configs/app.yaml` (`packages`).

## Where it comes from

**Deliberate copies**, so these robots can change without touching the others.

The arm robot, from recycling-ws (`examples/recycling-ws/engine/description/srf_recycling_ws_description/`, srf-examples commit `4fe6062`):

| Here | What |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` · `srdf/turtlebot3_manipulation.srdf` | The same robot: links, joints, limits, collision shapes, masses and self-collision pairs. Only the `package://` names differ |
| `meshes/turtlebot3_waffle_pi/base_project3.stl` | Chassis without the stock Pi camera bracket |
| `meshes/mount/` | Wrist bracket (`project3_wrist` · `project3_link5` · `project3_hardware`), flipped Pi camera bracket (`project3_pi_bracket`), D435 body (`RealSense-LICENSE`) |

The rest, from the robots srf-simulator provides (dooboostore-robotics/srf-simulator commit `c848316`):

| Here | Copied from (`libs/srf-simulator/data/robots/`) |
|---|---|
| `urdf/turtlebot3_waffle_pi.urdf` | `robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf` |
| `urdf/drone.urdf` | `drone_description/urdf/drone.urdf`, unchanged (no meshes) |
| `meshes/turtlebot3_waffle_pi/` (chassis, two tires, lds) | `robotis/turtlebot3_description/meshes/{bases,wheels,sensors}/`, unchanged |
| `meshes/open_manipulator_x/` (link1–4, two gripper palms) | `robotis/open_manipulator_x_description/meshes/`, unchanged |

If an original changes, carry the change over by hand; nothing regenerates these files. For the arm robot `tests/robot-description` fails until the copy is the same again.

## What was changed, and why

- `package://` names: this package instead of the original ones
- Nothing else. The camera frames of the arm robot are recycling-ws's: `camera_color_optical_frame` · `camera_depth_optical_frame` (wrist D435) and `pi_camera_optical_frame` (front). The robots without an arm keep `camera_rgb_optical_frame`

## Licenses

URDF and meshes of the stock parts are from ROBOTIS (turtlebot3, turtlebot3_manipulation, open_manipulator), Apache License 2.0 — https://github.com/ROBOTIS-GIT. The D435 mesh is Intel's (realsense2_description), Apache License 2.0 — `meshes/mount/RealSense-LICENSE`. The drone is srf-simulator's own (MIT)
