English · [한국어](README_KO.md)

# multi-snake-formation-driving

**Several robots drive in one line, like a snake.** Number 1 leads round the maze, number n follows number n−1. When a robot leaves to charge, the ones behind close the gap; when it comes back it joins at the end of the line.

## Who decides what

| Where | What it does |
|---|---|
| Control room (`viz/`, on the PC) | Order numbers, goals of every robot, distances, chargers, coming back, going home |
| Robot (`engine/`) | Finds its place on the map with its lidar, plans its path, drives, stops before obstacles, E-STOP |

Every robot is an App of its own and connects to the control room on port 9100. The robots do not talk to each other. Without the control room a robot drives at most to the last goal it was given.

## Starting (simulator)

```bash
./run-viz-web.sh          # the control room: http://localhost:8080/
./run-simulator.sh        # the lab with its robots; --headless for no window
```

In the tab "Formation": give every robot a number, then `Start mission`.

- **Number**: 1 leads. "–" takes a robot out of the line, also while it drives.
- **Automatic goal / Pick a place**: the control room chooses the goals, or you do: press = place, drag = heading.
- **Charge**: the robot drives to the nearest free charger, measured along the way it has to drive.
- **Get a number**, then **Return**: the robot joins at the end of the line.
- **Distance** to the robot in front: 20 cm by default, for each robot.
- **Map layers** (lower left): scan and costmaps, for each robot.

## Real robots

TurtleBot3 with an LDS-03 lidar and an OpenCR board, on 64-bit Linux. The firmware of each robot is in [firmware/](firmware/ABOUT.md).

```bash
./tools/cross/build-robot.sh                                   # cross build in Docker
CONTROL_ROOM=<address of this PC>:9100 ./deploy.sh user@robot  # puts it in ~/khh/multi-snake-formation-driving
```

Start it on the robot (the command is at the top of `deploy.sh`), then set its initial pose on the map: press the place, drag the heading.

## Known limits

- **The map of the lab does not fit the real lab well.** It was made with a depth camera, and the room in it is 3–5 % bigger than the lidar measures. On four real robots the estimated place drifted by 0.4 to 0.9 m while they drove. Make a map with the lidar of a robot before relying on it.
- The distance between robots was measured in the simulator only; they came as close as 8 cm there, before the spacing was made wider. It has not been measured again.
- `network.security` is off in `configs/`: anybody in the same network can connect. Turn it on outside a closed network.
- While a person drives a robot by teleop, the automatic stop before obstacles does not act.

## Tests

```bash
./build.sh tests && ./build/snake_formation_tests
```
