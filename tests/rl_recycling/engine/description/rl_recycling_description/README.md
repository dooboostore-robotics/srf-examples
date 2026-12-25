English · [한국어](README_KO.md)

# rl_recycling_description

The body model of the rl_recycling robot: ROBOTIS TurtleBot3 Waffle Pi + OpenMANIPULATOR-X, plus this robot's own parts: a **wrist RealSense D435** and a **flipped Pi camera bracket at the front of the chassis**.
The engine, simulator and viz use **the same body information (joints · links · camera poses · collision shapes)**, so TF, arm planning and camera projection match between the real robot and the simulator.

## Where it comes from

`urdf/turtlebot3_manipulation.urdf` is a **deliberate copy** of the robot srf-simulator provides,
`libs/srf-simulator/data/robots/robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf` (TurtleBot3 Waffle Pi + OpenMANIPULATOR-X, no RealSense), changed for this robot. The comment at the top of the file lists the changes:

- Pi camera: the stock bracket is flipped and hung at the front of the third layer, facing straight ahead (`pi_mount_joint` · `pi_camera_bracket`). The chassis mesh is `base_project3.stl` (the stock chassis without the Pi camera bracket)
- Wrist D435 on a 3D-printed bracket on `link5` (`wrist_bracket` · `camera_*`). The `link5` mesh is `project3_link5.stl`
- Arm joint limits: joint1~3 ±π (the stowed pose, joint2 −118.9° and joint3 87.5°, is outside ROBOTIS's limits), joint4 −1.79 ~ 2.04 so the gripper does not hit the forearm (the engine's `engine/nodes/mission/mission_policy.hpp`)
- Lidar: `base_scan` is this robot's box-shaped LDS, not the stock LDS-01 cylinder
- `ros2_control` blocks (Isaac / real hardware interfaces)

This folder stands on its own: the stock parts (wheels, arm links, gripper) are copies too (dooboostore-robotics/srf-simulator commit `c848316`), and every `package://` points to `rl_recycling_description`, the one line in `configs/app.yaml` (`packages`).
If the provided robot changes, compare it with this copy and carry the change over by hand; nothing regenerates this file.

The simulator robot is `rl_recycling::sim::WafflePiArm` (`simulator/robot/`), which derives from `srf_simulator::robots::robotis::TurtleBot3Manipulation` and gives it this URDF and SRDF.

## Who uses it

| File | Used by |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` | Engine `robot_state_publisher` (TF); simulator robot body (MuJoCo) · camera rendering · data tools; viz (draws the robot from the `robot_description` published by `robot_state_publisher` + meshes). The path is baked in at build time as `RL_RECYCLING_URDF_PATH` and can be overridden on the real robot with `--urdf` |
| `srdf/turtlebot3_manipulation.srdf` | Simulator arm self-collision checking (`srf_simulator::robots::ArmCollision`): the table of link pairs to skip. A copy of the provided SRDF plus the pairs of this robot's own parts |
| `meshes/` | `package://rl_recycling_description/meshes/...` in the URDF |

## Body layout

| Part | Links · joints | Details |
|---|---|---|
| Chassis | `base_footprint` → `base_link` (+0.010 m) | Origin at the wheel axle. The 0.266 × 0.266 m collision box sits at x = −0.064 (0.069 front · 0.197 rear). The front Pi camera reaches further: the Nav2 footprint is computed from every collision shape (`engine/robot_body`), 0.0855 front · 0.197 rear · 0.306 wide |
| Wheels | `wheel_left_joint` · `wheel_right_joint` | y = ±0.144. The engine uses the measured separation 0.287 m · radius 0.033 m (`wheel_separation` · `wheel_radius` in `engine/engine.hpp`) |
| Lidar | `base_scan` | (−0.024, 0, 0.122) from base_link |
| IMU | `imu_link` | (0, 0, 0.068) |
| Arm | `link1` (−0.092, 0, 0.091 from base_link) → `joint1~4` → `end_effector_link` | joint1~3 ±π, joint4 −1.79 ~ 2.04 rad (same as the engine's `kArmLower/Upper`) |
| Gripper | `gripper_left_joint` (+ `gripper_right_joint` mimic) | −0.010 ~ 0.019 m (per finger) |
| Wrist D435 | `link5` → `wrist_bracket` → `camera_*` | On a 3D-printed bracket, tilted 30° (0.5236 rad) forward and down. The engine uses frames `camera_color_optical_frame` · `camera_depth_optical_frame` |
| Pi camera | `base_link` → `pi_camera_link` (0.073, −0.011, 0.0468) → `pi_camera_optical_frame` | The stock bracket is flipped and hung at the front of the chassis's third layer, facing **straight ahead** (pitch 0). Its visual is the `pi_camera_bracket` mesh |

The Pi camera pose is an **estimate** taken from the mesh. After measuring it, update `pi_mount_joint` in the URDF.

## Meshes

| Folder | Contents |
|---|---|
| `meshes/open_manipulator_x/` | Arm links 1–4 and the gripper palms, unchanged from srf-simulator `robotis/open_manipulator_x_description/meshes/` (ROBOTIS, Apache License 2.0) |
| `meshes/turtlebot3_waffle_pi/left_tire.stl` · `right_tire.stl` | Wheels, unchanged from srf-simulator `robotis/turtlebot3_description/meshes/wheels/` (ROBOTIS, Apache License 2.0) |
| `meshes/turtlebot3_waffle_pi/base_project3.stl` | Chassis without the stock Pi camera bracket |
| `meshes/mount/` | Wrist bracket (`project3_wrist.stl` · `project3_link5.stl` · `project3_hardware.stl`), flipped Pi camera bracket (`project3_pi_bracket.stl`), D435 body (`RealSense-LICENSE`) |
| `meshes/make_project3_pi_bracket.py` | Builds `base_project3.stl` and the flipped Pi bracket from the stock chassis mesh (srf-simulator `robotis/turtlebot3_description/meshes/bases/waffle_pi_base.stl`) |
