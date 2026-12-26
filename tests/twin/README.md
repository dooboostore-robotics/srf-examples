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

## What is kept

`artifacts/twin-meter/<date_time>/`: `world/world.yaml`, `maps/`, `surface.ply`, `guide.yaml` (the measured values), `robot.urdf`. They show the inside of a home or an office, so git ignores them.

## Status

All 16 steps were run against the simulator only, not with a real robot. The network is open (`security: false` in `configs/`): use it only in a network you trust. The iPhone target does not work yet (no lidar scan). A measured world has holes where the camera did not look, and far walls can appear twice. The measured top speed and delay are not applied to the simulated robot.
