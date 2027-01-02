English · [한국어](README_KO.md)

# twin — measure a robot and its world, then run them in the simulator

Four programs. `twin-meter` attaches over the network to a running robot, real or simulated, and does not know which one it is.

| Command | What it does |
|---|---|
| `./run-simulator-twin-meter.sh` | the simulator in the role of the robot, and twin-meter: two windows |
| `./run-simulator.sh` | only the simulator (`configs/simulator/worlds/room.yaml`) |
| `./run-simulator.sh --measured last` | the world and body twin-meter measured last; `--measured DATE_TIME` for another one |
| `./run-real.sh` | on the robot: OpenCR, LDS-03, RealSense (needs `librealsense2`) |
| `./run-twin-meter.sh real HOST:9000` | twin-meter attached to that robot |
| `./run-viz-web.sh` | the web viewer |

## By hand in the simulator window

Tab "손으로 하기": draw a tape measure on the floor (`M`), drag the box to its end, drag the robot, tilt it with the four buttons or the rings. Before tilting, move the robot to a flat place with 1 m free on every side: the lidar must see the floor.

## With a real robot (not tried yet)

Everything below was tried only against the simulator. What is untested on a robot is listed at the end: write down here what you find.

**Bring:** a TurtleBot3 Waffle Pi (OpenCR, LDS-03, RealSense D435), a computer in the same network, a tape measure, a box of A4 paper, one sheet of A4, a black marker, tape. A flat floor with more than 1 m free on every side.

**On the robot, once**

1. Get the code: `git clone --recurse-submodules https://github.com/dooboostore-robotics/srf-examples.git`, later `git pull && git submodule update --init --recursive`.
2. Fixed device names, so that OpenCR is `/dev/opencr` and the lidar `/dev/tb3_lidar`: install the udev rules of [opencr-srf](../../libs/opencr-srf/README.md#stable-device-name-udev) and [lds03-srf](../../libs/lds03-srf/README.md#stable-device-name-udev). Without them give the ports yourself: `--opencr /dev/ttyACM0 --lidar /dev/ttyUSB0`.
3. Install `librealsense2` before the first build ([realsense-srf](../../libs/realsense-srf/README.md)). If the program prints "RealSense 없이 빌드됨", it was built without it and cannot make the world.

**Every time**

1. On the robot: `cd examples/twin && ./run-real.sh`. It is ready when it prints `[real] 0.0.0.0:9000`. The first build takes long. On a Raspberry Pi only this program is built, without Qt and the simulator. If it runs out of memory: `JOBS=1 ./run-real.sh`.
2. On the computer: `cd examples/twin && ./run-twin-meter.sh real ROBOT_IP:9000`.
3. Follow the 16 steps in the window. "움직여 봐" starts the driving: **the robot really moves**. `Space` stops it. Keep a hand near the power switch the first time.

| Steps | What happens | You |
|---|---|---|
| 1–4 | camera | draw the sheet, stick it on the box, put the box 0.5, 1.5 and 1.0 m from the lens |
| 5 | stands still | do not touch it |
| 6–9 | drives forward and back, turns left and right | keep the way clear |
| 10–13 | tilting: height of the lidar | lift one side slowly, then set it down |
| 14 | turns as fast as it can | stay more than 1 m away |
| 15 | the box goes | take it away |
| 16 | the map | drive with `W A S D`, then "지도 완성" |

4. Then, on the computer, `./run-simulator.sh --measured last` runs what was measured: the world, the body, and also the delay and the top speed. Delays up to 35 ms count as none, because twin-meter measures that much in a simulator without any delay.

**Look at these first on a real robot**

- **Direction of the wheels.** At step 6 it must go forward. If it goes back or turns, press `Space`: the signs are the two `-1.0` of `OpenCrHardware` in `real/main.cpp`.
- **Load of the robot's computer.** The robot stacks the depth camera into a 3D map for its costmap (`PointCloudReconstructionNode` in `engine/engine.cpp`). This ran on the GPU of a Mac and was never measured on a Raspberry Pi. If the robot stutters, start with a larger `voxel_size` there.
- **Wheel separation.** twin-meter finds the distance the robot turns by, not the one a tape shows: a wide or slipping tire makes it larger. The simulator had the same fault (298.5 mm for 288 mm, its flat wheels rubbed while turning) until its wheels were made to roll on the middle of the tire; now it comes out as 290 ± 3 mm. A few millimetres more than the tape is normal, 2 cm is not.
- **Lidar height.** In the simulator it came out about 3 mm too low (128 – 129 instead of 132 mm), which is inside its own ± 6 mm.
- **Network.** There is no password (`security: false`). Use only a network you trust.

## If the box is not where you were told to put it

The box has to stand still for a second before it counts. From the second place on, twin-meter compares how much smaller the sheet looks with how much farther the lidar feels it. A box more than about 2 to 4 cm off (the farther, the coarser) is reported, and the distance found is used instead of the tape. This needs a lidar that sees the box.

## The last step is yours

After the box is gone you drive the robot from the twin-meter window (`W A S D` or the arrow keys) and it makes the map. It refuses to go where something is closer than 35 cm. While you drive it also keeps correcting the wheels and the depth camera, so drive both straight and in curves. The color camera stays as the box gave it: correcting it while driving was tried and made it worse (points 1 – 3 m away were 1.4 – 1.6 px off without, 2.1 – 3.2 px with), because the place the robot knows itself to be wobbles by about 14 mm and 0.3°. If you carry the robot, it says that it lost its place, adds nothing to the map, and finds itself again when it stands still within 3 m of where it was. "지도 완성" saves the map, the world and the body, and ends. Closing the window earlier also keeps what was seen.

## Measure one step again

On the right side of the twin-meter window, a step that is done has a button "… 다시": only that step is measured again, the other values stay. "모두 다시" measures the whole group again.

## Drive in the measured world

`./run-simulator.sh` and `./run-viz-web.sh` (http://localhost:8080). Load a map in the Map tab, press "Initialpose Estimate" in the Navigation tab and drag on the map, then "Go". In a room that looks the same from two sides a wrong initial pose is not noticed. Planner and controller can be changed in the same tab. The costmaps hold the lidar, the depth camera and the 3D map: what is up to 0.5 m high blocks the path, and the 3D view shows them up to 3 m.

## What is kept

`artifacts/twin-meter/<date_time>/`: `world/world.yaml`, `maps/` (with a depth camera also `splats.ply`, the picture-like look: written behind, and once more when it is learned, so leave the window open), `surface.ply`, `guide.yaml` (the measured values), `robot.urdf`. They show the inside of a home or an office, so git ignores them.

## Status

All 16 steps were run against the simulator only, not with a real robot. The network is open (`security: false` in `configs/`): use it only in a network you trust. The iPhone target does not work yet (no lidar scan). A measured world has holes where the camera did not look, and far walls can appear twice. The measured top speed and delay are not applied to the simulated robot.
