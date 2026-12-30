English · [한국어](README_KO.md)

# rl_nav — training the driving policy

Follows the path from the current planner to the goal and goes around boxes that block it. Observations · actions are in [env.py](env.py), rewards in [reward.py](reward.py), the choice of scenes in [command.py](command.py), all numbers in [env_cfg.py](env_cfg.py) · [agent.py](agent.py). Layout and run scripts: [../README.md](../README.md).

```bash
# 1. Take the world to learn in out of the current simulator · planner (run here. world/out is not in git)
#    srf-simulator finds MuJoCo: when none is installed it downloads and builds it. For one you already built: -Dmujoco_DIR=<folder of mujocoConfig.cmake>
cmake -S world -B world/build -DCMAKE_BUILD_TYPE=Release && cmake --build world/build --target export_world -j
mkdir -p world/out && world/build/export_world world/out
```

```bash
# 2. Train (in ml/) → rl_nav/runs/<time>/
./run-training.sh rl_nav                      # to continue: --checkpoint rl_nav/runs/<time>/checkpoints/model_99.pt
./run-evaluate.sh rl_nav rl_nav/runs/<time>/checkpoints/model_99.pt      # final numbers: env.command.scenes=scenes_test.txt (not used for choosing)
./run-evaluate.sh rl_nav pursuit              # baselines: zero | random | pursuit
```

## Body

Contact · clearance · the planner's path all use the same body: a polygon of all collision shapes of the model, projected on the floor in the driving pose (`footprint` in `../robot_cfg.py`, front 0.0855 · rear 0.197 · width 0.306 m). In rounds with a held object the front reaches 0.167 m (`held`), and the stop · slowdown polygons get longer in front by as much. The held object is not in the physics (only its weight); when the body overlaps something it counts as contact.
It is not edited by hand: when the robot model changes, a test tells you the model's values; write them down and take the scenes out again with step 1.

## Measured

Simulation on a laptop, 2026-12-24. The policy is `model_610.pt` of run `20261224-055335` (15 million steps), on 500 scenes with 3 seeds (1,500 rounds). **Not measured on a real robot yet.** It was not compared with the app's controller (RPP).

| | Arrived | Contact | Timeout |
|---|---|---|---|
| policy | 96.8 % | 0.7 % | 2.5 % |
| pursuit (only follows the path at 0.2 m/s) | 86.1 % | 0.7 % | 13.1 % |

The policy alone with fixed delays (measured before the rule for placing boxes changed, so it cannot be compared directly with the table above):

| Commands late by | 0 | 50 | 100 | 150 | 200 ms |
|---|---|---|---|---|---|
| Arrived (%) | 96.7 | 96.7 | 96.5 | 96.5 | 96.7 |
| Contact (%) | 0.3 | 0.5 | 0.5 | 0.6 | 0.7 |
| Time taken (s) | 6.67 | 6.68 | 6.84 | 6.97 | 7.09 |

This policy learned when the body was written down smaller than it is now, with a delay of 0–100 ms. It has not been trained again with the current body and delay (0–200 ms).

## Replanning

With `env.replan.enabled=true` it does as the app does: it adds boxes seen by the lidar to the map, checks every 1 s whether the path is blocked, and plans a new path from where the robot is (`planner.py` gives the same answers as the costs · path search of srf-nav: a test compares them with the answers in `world/out/plans.txt`). With no path it stands and asks again, without penalty meanwhile. The default is off; then it uses the one path written in the scene to the end.
The verdict "blocked" is the app's own too: a box within 0.0855 m of the path (the front end of the body) is blocked, and at 0.0855–0.153 m it does not count as blocked although the side of the body would catch. In such places plain pursuit is caught by the stop polygon and stands until the round ends. In the score table, replans · waited are how often it planned again and how long it stood waiting.
For the final numbers, `env.command.scenes=scenes_rules.txt` (not used for choosing).

The baseline pursuit only follows the path at 0.2 m/s and knows nothing of boxes. Beating it does not mean beating the app's controller (RPP): only a mission comparison can say that.
