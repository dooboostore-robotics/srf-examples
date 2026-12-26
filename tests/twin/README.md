English · [한국어](README_KO.md)

# twin — measure a robot and its world, then run them in the simulator

Four programs. `twin-meter` attaches over the network to a running robot, real or simulated, and does not know which one it is.

| Command | What it does |
|---|---|
| `./run-simulator-twin-meter.sh` | the simulator in the role of the robot, and twin-meter: two windows |
| `./run-simulator.sh` | only the simulator (`configs/worlds/room.yaml`) |
| `./run-simulator.sh --measured last` | the world and body twin-meter measured last; `--measured DATE_TIME` for another one |
| `./run-real.sh` | on the robot: OpenCR, LDS-03, RealSense (needs `librealsense2`) |
| `./run-twin-meter.sh real HOST:9000` | twin-meter attached to that robot |
| `./run-viz-web.sh` | the web viewer |

## By hand in the simulator window

Tab "손으로 하기": draw a tape measure on the floor (`M`), drag the box to its end, drag the robot, tilt it with the four buttons or the rings. Before tilting, move the robot to a flat place with 1 m free on every side: the lidar must see the floor.

## If the box is not where you were told to put it

The box has to stand still for a second before it counts. From the second place on, twin-meter compares how much smaller the sheet looks with how much farther the lidar feels it. A box more than about 2 to 4 cm off (the farther, the coarser) is reported, and the distance found is used instead of the tape. This needs a lidar that sees the box.

## The last step is yours

After the box is gone you drive the robot from the twin-meter window (`W A S D` or the arrow keys) and it makes the map. It refuses to go where something is closer than 35 cm. While you drive it also keeps correcting the wheels and the depth camera, so drive both straight and in curves. If you carry the robot, it says that it lost its place, adds nothing to the map, and finds itself again when it stands still within 3 m of where it was. "지도 완성" saves the map, the world and the body, and ends. Closing the window earlier also keeps what was seen.

## Measure one step again

On the right side of the twin-meter window, a step that is done has a button "… 다시": only that step is measured again, the other values stay. "모두 다시" measures the whole group again.

## Drive in the measured world

`./run-simulator.sh` and `./run-viz-web.sh` (http://localhost:8080). Load a map in the Map tab, press "Initialpose Estimate" in the Navigation tab and drag on the map, then "Go". In a room that looks the same from two sides a wrong initial pose is not noticed. Planner and controller can be changed in the same tab. The costmaps hold the lidar, the depth camera and the 3D map: what is up to 0.5 m high blocks the path, and the 3D view shows them up to 3 m.

## What is kept

`artifacts/twin-meter/<date_time>/`: `world/world.yaml`, `maps/` (with a depth camera also `splats.ply`, the picture-like look: written behind, and once more when it is learned, so leave the window open), `surface.ply`, `guide.yaml` (the measured values), `robot.urdf`. They show the inside of a home or an office, so git ignores them.

## Status

All 16 steps were run against the simulator only, not with a real robot. The network is open (`security: false` in `configs/`): use it only in a network you trust. The iPhone target does not work yet (no lidar scan). A measured world has holes where the camera did not look, and far walls can appear twice. The measured top speed and delay are not applied to the simulated robot.
