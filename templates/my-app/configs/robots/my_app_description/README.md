English · [한국어](README_KO.md)

# my_app_description

A **deliberate copy** of ROBOTIS TurtleBot3 Waffle Pi from srf-simulator (`libs/srf-simulator/data/robots/robotis/turtlebot3_description/`), so this robot can change without touching the others. Every mesh the URDF names is here and every `package://` points to `my_app_description`, the one line in `configs/app.yaml` (`packages`). Nothing regenerates these files.

| Folder | Contents |
|---|---|
| `urdf/turtlebot3_waffle_pi.urdf` | links, joints, collision shapes. How it moves (motors, noise) is in `configs/simulator/robots/turtlebot.yaml` |
| `meshes/turtlebot3_waffle_pi/` | chassis, two tires, lidar |

URDF and meshes are from ROBOTIS, Apache License 2.0: https://github.com/ROBOTIS-GIT/turtlebot3
