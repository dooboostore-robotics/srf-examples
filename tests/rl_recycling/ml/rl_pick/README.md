English · [한국어](README_KO.md)

# rl_pick — training the picking (descend) policy

From the moment the hand is 8 cm above the object until it stands where it will close. Closing · lifting · folding are fixed motions, as in the mission, and the score is whether the object is in the hand once the arm is folded. Observations · actions are in [env.py](env.py), rewards in [reward.py](reward.py), the choice of objects in [command.py](command.py), all numbers in [env_cfg.py](env_cfg.py) · [agent.py](agent.py). Layout and run scripts: [../README.md](../README.md).

Not trained yet. When the position error is small, descending straight already picks almost everything. Training starts once it is decided what it should see and learn from.

```bash
# 1. Take the world to learn in out of the current simulator (run here. world/out is not in git). Objects are rigid
cmake -S world -B world/build -DCMAKE_BUILD_TYPE=Release && cmake --build world/build --target export_world -j
mkdir -p world/out && world/build/export_world world/out
```

```bash
# 2. Baselines (in ml/): descend straight, or straight with the grasp point a constant further away (sweep goes through values of that constant)
./run-evaluate.sh rl_pick straight            # straight | best | sweep. To make the seen position wrong: env.error.standing.bias=[0.02,0]

# 3. Train → rl_pick/runs/<time>/
./run-training.sh rl_pick
```
