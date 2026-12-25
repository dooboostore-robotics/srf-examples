English · [한국어](README_KO.md)

# arm-planning

Scores reaching between objects on a desk. It finds a path with a 3D map made from the wrist D435 (simulated depth), really moves in MuJoCo and counts the contacts. It uses only the libraries in `libs/`. It is not a ctest: run it by hand when you want to measure.

## Flow

```mermaid
flowchart LR
    S["scene (seed)<br/>boxes · cans<br/>3–6 objects"] --> L["looking around<br/>while approaching"]
    L -- "depth" --> M["3D map<br/>TsdfMap"]
    M --> P["planning<br/>now · sim<br/>· real"]
    P --> R["moving in<br/>MuJoCo"]
    R --> O["contact · arrived<br/>refused · ms"]
```

![The same desk · the same goal (simulation, seed 18): above, now hits a box and knocks it over; below, sim plans with the 3D map and reaches without touching the box](docs/images/weave.jpg)

## Running

```bash
cmake -S tests -B tests/build -DCMAKE_BUILD_TYPE=Release && cmake --build tests/build -j$(nproc) --target arm_planning_trial
d=examples/recycling-ws/engine/description/srf_recycling_ws_description r=libs/srf-simulator/data/robots/robotis
tests/build/arm-planning/arm_planning_trial --urdf $d/urdf/turtlebot3_manipulation.urdf --srdf $d/srdf/turtlebot3_manipulation.srdf \
  --packages srf_recycling_ws_description=$d,turtlebot3_description=$r/turtlebot3_description,open_manipulator_x_description=$r/open_manipulator_x_description \
  --from 3000 --scenes 4
```

The room, the desk and the robot are in `configs/worlds/desk.yaml`. Boxes and cans on the desk, and the height of the desk, change with the seed (`trial.cpp`); the scoring knows the place and size of the desk, so the program stops if the file has another one.

| Option | What it does |
|---|---|
| `--from` · `--scenes` · `--goals` | First seed (1000) · number of scenes (10) · goals per scene (4) |
| `--device` | Where the map is computed (`cpu`) |
| `--approach` | Distance to approach from. 0 = look around right where it starts |
| `--why` · `--self` · `--pieces` · `--grasp [--floor]` | Instead of the table, separate the reasons: blocking cells · own body · dropped pieces · grasping an object |
| `--nodes configs/sim.yaml` | Instead of the table, one run with the real nodes (services · actions) |
| `--shots DIR` | Keep pictures |

Methods · criteria · which seeds were looked at and when: the comment at the top of [trial.cpp](trial.cpp) is the authority. Seeds 1–20 are for trying out, and a seed used once in a table is not looked at when making changes.

## Settings

Apps also use these files as an example. None of them is chosen automatically.

| File | What |
|---|---|
| [configs/arm.yaml](configs/arm.yaml) | Shared values. Not used directly |
| [configs/sim.yaml](configs/sim.yaml) | Simulation: drops small floating pieces (under 10 cells) |
| [configs/real.yaml](configs/real.yaml) | Real: does not drop pieces. Not run on a real arm yet |

## Measured

Simulation on a laptop, seeds 3000–3107 (108 scenes, 379 goals), 2026-12-23. **Not measured on a real robot yet.**

| Method | Arrived without contact | Touched an object / own body | Refused | Planning time, median |
|---|---|---|---|---|
| `now`: straight, without a map | 350 / 379 | 14 / 15 | 0 | 0.4 ms |
| `sim`: 3D map, after looking around | 326 / 379 | 0 / 0 | 53 | 254 ms (95 % within 648 ms) |
| Treating unseen space as blocked | 0 / 379 | 0 / 0 | 379 | — |

The table 4000–4107 with the current settings (`real` also treats the space it passed through as free), grasping objects, and trajectory optimization are being measured.

## Measuring tools

| Program | What |
|---|---|
| `arm_planning_unseen` | Share of unseen space (simulated depth) |
| `arm_planning_relax` · [measure/relax.py](measure/relax.py) | How far unseen space may be relaxed |
| `arm_planning_false_carve` | How often false far depth carves near objects out of the map (recordings of a real D435) |
| [measure/self_gap.py](measure/self_gap.py) | Gaps to the own body, measured on the meshes |
