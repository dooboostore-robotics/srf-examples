English · [한국어](README_KO.md)

# rgbd_slam_description

The bodies rgbd-slam runs with: cameras held in the hand (`handheld*.urdf`) and simple wheeled robots (`turtlebot*.urdf`). Written for this app. The bodies are boxes; the camera is the D435 mesh.

| Here | Copied from |
|---|---|
| `meshes/mount/D435_body.stl` · `RealSense-LICENSE` | `examples/rl_recycling/engine/description/rl_recycling_description/meshes/mount/`, unchanged (Intel realsense2_description, Apache License 2.0) |

`camera_link` is where realsense2_description puts it (left infrared lens, x forward), so the mesh has that package's visual origin. It is only drawn: the camera has no collision shape.

The simulator reads all of them, `rgbd_slam_real` reads `handheld_d435.urdf`. A replay does not read this folder: the body comes from the recording.
