English · [한국어](README_KO.md)

# ml — where the chameleon learns

The tools are in [libs/srf-gym](../../../libs/srf-gym/README.md); only the tasks are here.

| Task | What |
|---|---|
| [rl_walk](rl_walk) | Walks straight on down and up stairs and over what lies on the floor. 389 observations, 16 joint targets, 25 Hz |

```bash
cmake -S rl_walk/world -B rl_walk/world/build -DCMAKE_BUILD_TYPE=Release && cmake --build rl_walk/world/build   # once: the chameleon of the C++ simulator, for the training
rl_walk/world/build/export_world ../configs/app.yaml rl_walk/world/ground.yaml rl_walk/world/out
./run-training.sh rl_walk --label full                               # → rl_walk/runs/<time>_full/ (policy/ included)
./run-training.sh rl_walk --label full --picture_interval 60 --video_interval 100 --video_envs 4   # a picture of four of the worlds every minute, a film every 100 iterations
./run-training-board.sh rl_walk                                      # all runs on one page, also while they learn
./run-evaluate.sh rl_walk rl_walk/runs/<time>_full/checkpoints/model_<N>.pt   # to compare with: stand, random
./run-evaluate.sh rl_walk picture                                    # → rl_walk/runs/worlds.png, near.png
cp rl_walk/runs/<time>_full/policy/* ../artifacts/ml/rl_walk/        # put it into the app
```

**World.** A square pit, another one in each world: from the rim ten steps down, a landing, ten more, the bottom with sills lying about, and the same up again on the other side. Each step has its own height (80 to 100 % of the level, at most 10 cm) and depth (20 to 45 cm); landing, bottom, sills and the angle it comes at are random too. Every fourth world is a flat field instead, full of blocks, pucks (cylinders) and round bumps up to 6 cm high; they lie on the landings and the bottom of the pits too. A world gets higher when its chameleon gets over it. `configs/simulator/worlds/pit.yaml` is one of them for the app.

**Sees.** Speed wanted, how far it is turned from its way, tilt, turning, angle and speed and load of the 16 motors, what it told them last, the amperes of both OpenCR, and the floor around it as 21 x 15 squares of 5 cm. Every value is one the real one has too. Defined at the top of [rl_walk/env.py](rl_walk/env.py); `samples.json` is used to test that the C++ code makes the same ones (`tests/test_learned_walk.cpp`).

**Good.** Going forward and getting over something; bad are falling and power. Smaller ones against slipping, feet that push against each other and jerks are in [rl_walk/env_cfg.py](rl_walk/env_cfg.py).

Stairs, levels that rise and squares of the floor as in [legged_gym](https://github.com/leggedrobotics/legged_gym). Other than there: the load of each motor and of each board is seen, and the joint targets are of position servos with their own speed profile.

On the page: **Legs → Policy**. It only walks forward with it; for everything else it goes back to the algorithm on even ground.
