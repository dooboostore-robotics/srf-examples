English · [한국어](README_KO.md)

# ml — where the recycling robot learns

The tools are in [libs/srf-gym](https://github.com/dooboostore-robotics/srf-gym); only the tasks are here. Layout · names · the way of running follow our Isaac Lab training folder.

## Flow

```mermaid
flowchart LR
    S["mission sim<br/>· planner"] -- "export_world" --> W["world to learn in<br/>MJCF · scenes"]
    W --> T["run-training"]
    T --> R["runs/time<br/>checkpoints"]
    R --> E["run-evaluate<br/>report.html"]
    R --> O["run-make-onnx"]
    O --> A["plugged into the app<br/>(off by default)"]
```

| Folder | What |
|---|---|
| [rl_nav](rl_nav) | Driving policy (reinforcement learning) |
| [rl_pick](rl_pick) | Picking policy (reinforcement learning). Not trained yet |
| object-detect | Finding objects (learning from images). Learns with `srf_gym.supervised`; its own part is the network, the data and the score |
| [robot_cfg.py](robot_cfg.py) | The robot's numbers shared by the two reinforcement learning tasks (body · wheels · arm motors). Joint limits are read from the model |

```bash
./run-training.sh rl_nav --num_envs 1024 --label v2 env.rewards.near=-2.0    # → rl_nav/runs/<time>_v2/
./run-evaluate.sh rl_nav rl_nav/runs/<time>/checkpoints/model_610.pt         # or something to compare with: pursuit
./run-make-onnx.sh rl_nav/runs/<time>/checkpoints/model_610.pt <output folder>
./run-training-report.sh rl_nav                                              # report.html of the latest run
```

`-h` for usage. Python is `libs/srf-gym/.venv` (made by `libs/srf-gym/setup.sh`); for another one, `PYTHON=<python>`.
Values measured on a real robot (fit.json of srf-twin) go into `NAME` · `CALIBRATION` in [robot_cfg.py](robot_cfg.py). Left empty (the default), it randomizes within ranges written by hand. So far only the wheel ratio · floor friction · body weight of rl_nav are read; the delay is not. What it randomized with is kept in `randomize.source` of the run's `params/env.yaml`.
Settings are in the task's `env_cfg.py` · `agent.py` and are changed on the command line with `env.<name>=value` · `agent.<name>=value`. The full set, including inherited values, is kept per run in `params/{env,agent}.yaml`, and scoring · exporting read that.

## Task folder

```text
__init__.py   registration (register)  env.py       observations · actions · termination · randomization
env_cfg.py    all numbers of the env   command.py   what each round is given (scene · path · object)
agent.py      learner (PPO) values     reward.py    reward terms (each one is logged)
evaluate.py   measures · baselines     test_env.py  tests: python -m unittest rl_nav.test_env in ml/
world/        tool that takes the world to learn in out of the simulator
```

## What differs from Isaac

| What | Isaac | Here | Why |
|---|---|---|---|
| Simulator | Isaac Sim (USD) | mujoco-warp (MJCF) | The mission sim is MuJoCo. Only learning in the same world makes a comparison possible |
| Training scripts | Isaac Lab's train.py · play.py | `srf_gym.train` · `evaluate` · `export` | Those scripts start Isaac Sim. The learner is the same RSL-RL |
| Playback (`--play`) | inside run-training.sh | `run-evaluate.sh` | Not for watching in a window: it scores fixed scenes, one round each |
| Overrides | Hydra | Same form (`env.x.y=value`), without Hydra | No extra dependency. An unknown name or a wrong type stops it |
| Robot file | one per task folder | one `robot_cfg.py` | It is the same robot. Two files would drift apart |
| Report code | a report.py per task | one `srf_gym.report`, only the pictures in the task's evaluate.py | The same reason |
| Where results go | `artifacts/<task>/training/` | `<task>/runs/` | Runs that already exist are not moved |
| Logging | TensorBoard event | `log.jsonl` + `report.html` | One file is enough |
| Observations · rewards | computed inside DirectRLEnv | named terms (Isaac Lab's manager style) | The names · order in the policy folder come from here, and rewards are logged per term |

| Run script | Here | Why |
|---|---|---|
| run-training.sh | yes | |
| run-make-onnx.sh | yes (no `--quantize`) | The policy is small, so it gains nothing |
| run-training-report.sh | yes | |
| run-evaluate.sh | added | In place of `--play` |
| run-calibration.sh | no | srf-twin matches real and simulated |
| run-usd.sh | no | USD is not used. The task's `world/` takes the world out |
| run-world.sh | no | The mission sim shows it in a window |
| run-tensorboard.sh · run-tb-summary.sh | no | There is no TensorBoard log. Curves are in report.html, numbers in the terminal while training |

## Old runs

A run without `params/` stops instead of being scored · exported · continued: nobody knows what it learned with. Of the runs before 2026-12-24 08:00, `20261223-235651` and `20261224-055335` had the values of their `train.yaml` copied over. Their reports cannot be made again (there is no `report.json`).
