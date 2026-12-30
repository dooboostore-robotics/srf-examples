English · [한국어](README_KO.md)

# ml — where the arm learns

The tools are in [libs/srf-gym](../../../libs/srf-gym/README.md); only the tasks are here.

| Task | What |
|---|---|
| [rl_reach](rl_reach) | Takes the fingertip to a target position and pitch. 12 observations, 4 joint velocities, 25 Hz |

```bash
./run-training.sh rl_reach --label fast                              # → rl_reach/runs/<time>_fast/ (policy/ included)
./run-training.sh rl_reach --label gentle env.action.speed=0.6 env.command.period=6.0 env.episode_length_s=12.0
./run-evaluate.sh rl_reach rl_reach/runs/<time>_fast/checkpoints/model_<N>.pt     # to compare with: inverse
cp rl_reach/runs/<time>_fast/policy/* ../artifacts/ml/rl_reach/fast/     # put it into the app
```

A slow policy needs more time per goal to learn: at 0.6 rad/s, 3 seconds were not enough.

Evaluation (in the training world; arrived = 5 mm and 3°):

| | Arrived | Fingertip error | Angle error | Time | Fastest joint |
|---|---|---|---|---|---|
| `fast` (limit 1.2 rad/s) | 79 % | 4.6 mm | 1.2° | 1.8 s | 1.27 rad/s |
| `gentle` (limit 0.6 rad/s) | 95 % | 4.4 mm | 0.7° | 2.8 s | 0.67 rad/s |
| `inverse` (inverse kinematics, straight there) | 22 % | 7.7 mm | | | |

Results inside the app's controller are in [../README.md](../README.md). A policy folder is `policy.yaml` (names, sizes, hash), `policy.onnx` and `samples.json`. The observation is defined at the top of [rl_reach/env.py](rl_reach/env.py); `samples.json` is used to test that the C++ code makes the same one (`tests/test_reach.cpp`).
