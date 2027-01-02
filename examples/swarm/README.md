English · [한국어](README_KO.md)

# swarm — 48 drones, two leaders, one operator

Two leaders command 24 drones each. When a leader dies, its drones move to the other leader by themselves, the running show waits for them and goes on, and they go home when the leader is back. One person flies all of it from a web page: like a strategy game, or as a drone show made from a drawing, a text or a photo. **No real drone has flown this.** What is missing is the hardware: the program for a real drone is here and flies the simulated flight controllers through the same protocol (MAVLink).

![the web console](docs/images/swarm.gif)

```mermaid
flowchart LR
  V["web console"] -- order · check --> L1["leader1"]
  V -- order · check --> L2["leader2"]
  L1 <-- plans --> L2
  L1 -- the plan · who is where --> S1["drones 1–24"]
  L2 -- the plan · who is where --> S2["drones 25–48"]
  S1 -. "leader1 is silent" .-> L2
  S2 -. "leader2 is silent" .-> L1
```

## Run

Four terminals. Close one leader with Ctrl-C to see its drones move.

| Command | What it does |
|---|---|
| `./run-leader.sh 1` · `./run-leader.sh 2` | The leaders (ports 9001, 9002). The first build also makes the keys |
| `./run-simulator.sh` | The 48 drones. `--headless` runs without a window |
| `./run-viz-web.sh` | The console: http://localhost:8080 (`WEB_PORT=8099` for another port). On a phone in the same Wi-Fi: add `--bind 0.0.0.0`, open `http://<this computer>:8080/?left=0&right=0` and enter the PIN from the terminal |
| `./run-real.sh drone07` | The program of one real drone, on the computer it carries: [below](#a-real-drone) |
| `./run-failover.sh` | Kills, revives and freezes a leader during a show and prints the table below (about 3 minutes, no window) |

## The console

| Where | What |
|---|---|
| Top | Each leader, drones that are well, the nearest two drones, the largest error, the oldest news, the lowest battery. `STOP ALL` (Space) stops every drone where it is |
| Left | Every drone, the worst first. Type `1-12`, `g1` or `leader1` and press Enter to select. Drones with an error cannot be filtered away |
| Middle | The drones where they really are. `Audience` hides the operator's marks |
| Below | The timeline: scenes, the distance of the nearest two, the speed. Drag it to see the drones at that moment before they fly |
| Right | Control (orders), My picture, Show (pictures and take-off), Log (every order as JSON to copy, and what the leaders say) |

**Like a strategy game.** Drag to select, right click to send, right drag to line up along the line you draw, Ctrl+1–9 to store a group, `M` move, `P` patrol, `S` stop, `H` home, `L` land, `G` `O` `V` formations.

![right drag](docs/images/formation.png)

**A picture somebody asks for.** Drop or paste an image. The background is taken out, dark colors become light, and the page shows how it will look with the drones you have. `Fly it now` sends it up. A plain background works best; for a busy photo, move the slider, or use the eraser and the pen.

![a picture from an image](docs/images/picture.png)

A tree, Santa, Rudolph and a present are ready as buttons:

![four Christmas pictures](docs/images/christmas.png)

**A show.** Put scenes in a row, and set how long each stays. A leader first flies the show in calculation. `LAUNCH` works only when every line of the checklist is green or yellow, and only when it is held down. A stop, another tab or another window drops what is still held or chosen: a take-off, an order button, a line, and the move or patrol mode. A stop goes to every leader the screen knows, also to one that is silent. On a touch screen a move is sent when the finger is lifted, and two fingers only zoom and turn.

| Checked before take-off | Limit |
|---|---|
| Every chosen drone answers and is where it should be | |
| Battery | 30 % for a show that repeats, else 15 % and its flying time |
| A leader is there (yellow: no spare leader) | |
| The show was calculated from where the drones are now | |
| The nearest two on the way | 0.45 m or more |
| The fastest | 3 m/s or less |
| Fence · ceiling | 20 m · 25 m |

## When a leader dies

![24 drones without a leader](docs/images/failover.png)

The settings are in [configs/leader1.yaml](configs/leader1.yaml) and [leader2.yaml](configs/leader2.yaml). The drones know only their own leader; it tells them who the spare is.

`./run-failover.sh`, 2026-12-27, 48 drones flying one show (ring ↔ grid) at 2 m/s, with GPS error and gusts ([configs/simulator_devices.yaml](configs/simulator_devices.yaml)). `--radio` puts a bad radio between the drones and the leaders ([tools/radio.py](tools/radio.py)): 10–40 ms late, and every link is cut for 0.3–2 s about once a minute.

| What was done | Good radio | Bad radio (3 runs) |
|---|---|---|
| leader1 killed → all 48 with leader2 | 3.3–3.6 s | 3.9–8.0 s |
| leader1 started again → 24 back home (`return: 5`) | 8.5–8.9 s | 6.6–28 s |
| leader1 frozen → all 48 with leader2 | 2.8 s | 3.9–4.9 s |
| leader1 runs again → 24 back home | 8.1 s | 8.2–12.6 s |
| Longest time a drone had no leader | 2.9 s | 7.7 s |
| Nearest two drones in the whole run (they touch at 32 cm) | 46 cm | 41 cm |

Every drone has the plan and flies it by itself, so the show goes on while a leader is gone. After 10 s without a leader the drone stops, and the others stop at the same moment. When some drones fall behind, everybody waits. If a drone never comes back, press `Go on without them`.

## How it works

**The swarm itself is a library:** [srf-drone-swarm](https://github.com/dooboostore-robotics/srf-drone-swarm) (plans, leader, member, device interfaces). This project adds a drone, its hardware, the simulator and the console.

- One order is a list of scenes, one point for each drone: a move, a patrol, a formation and a show are all the same thing ([flight.hpp](https://github.com/dooboostore-robotics/srf-drone-swarm/blob/main/include/srf_drone_swarm/flight.hpp)).
- Who flies to which point is chosen so that the sum of the squared distances is the smallest. Then straight paths flown together do not meet, if the points are far enough apart (CAPT: Turpin, Michael, Kumar).
- The plan goes to both leaders. Both calculate the same places from it, so the other one can go on at once.
- Each drone has three devices, each behind its own interface: flight controller, LED module, battery ([srf-drone-swarm](https://github.com/dooboostore-robotics/srf-drone-swarm)). The same [Engine](engine/engine.hpp) runs on the simulated ones ([simulator/hardware/](simulator/hardware)) and on real ones ([real/](real)).
- The console shows what the devices say. The color on the console is the one the drone reads back from its LED module, not the one it was asked for. An empty circle is a dark LED, a dashed circle means the color is not known. To see a fault, put a drone in `broken_lights` of [simulator_devices.yaml](configs/simulator_devices.yaml).
- Below 5 % battery a drone lands where it is, whatever the leader says.
- The 2D and 3D map show the drones that are chosen in `Target` at the top.

## A real drone

```bash
./run-real.sh drone07          # reports its place and battery, never arms
./run-real.sh drone07 --fly    # arms and takes off when the leader sends it up
```

- For a PX4 flight controller with RTK GPS. It talks MAVLink on UDP 14540; a serial port needs `mavlink-router`. Set the common origin in [configs/drone.yaml](configs/drone.yaml).
- When a person takes over with the remote control, the program does not take the drone back.
- **Tested only with the simulated flight controllers**, not with PX4 itself. All 48 programs at once: `./run-simulator.sh --autopilots`, then `./run-real.sh all --fly`.
- There is no driver for an LED module yet: the console shows its color as unknown.

## Limits

- Two separate orders can cross. The drones push each other away, but nothing is guaranteed: in one test they came to 21 cm, a collision. Inside one order the calculated paths are safe; wind and a bad radio take from that (the table above).
- The simulated drone follows the asked velocity (0.15 s late). It does not tilt; propeller forces and the wind from the drones above are not simulated. A real swarm needs wider gaps.
- The leaders' clocks must agree (NTP).
- All drones of a squad use one key.
