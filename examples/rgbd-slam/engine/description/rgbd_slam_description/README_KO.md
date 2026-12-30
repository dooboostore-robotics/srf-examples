[English](README.md) · 한국어

# rgbd_slam_description

rgbd-slam 이 쓰는 몸들: 손에 든 카메라 (`handheld*.urdf`) 와 간단한 바퀴 로봇 (`turtlebot*.urdf`). 이 앱을 위해 썼다. 몸은 상자이고, 카메라는 D435 메시다.

| 여기 | 복사해 온 곳 |
|---|---|
| `meshes/mount/D435_body.stl` · `RealSense-LICENSE` | `examples/rl_recycling/engine/description/rl_recycling_description/meshes/mount/`, 그대로 (Intel realsense2_description, Apache License 2.0) |

`camera_link` 는 realsense2_description 이 두는 자리 (왼쪽 적외선 렌즈, x 가 앞) 에 있어서, 메시의 visual 원점도 그 패키지의 것이다. 그리기만 한다: 카메라에는 충돌 형상이 없다.

시뮬레이터는 이것들을 모두 읽고, `rgbd_slam_real` 은 `handheld_d435.urdf` 를 읽는다. 재생은 이 폴더를 읽지 않는다: 몸은 녹화에서 온다.
