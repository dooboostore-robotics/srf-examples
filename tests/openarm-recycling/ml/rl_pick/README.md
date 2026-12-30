# rl_pick — one policy that picks what it is told to pick

An arm beside the belt gets the place of an item, reaches it, closes the hand and lifts it. The same policy runs on every arm: the left arm is learned, the right arm is its mirror image. Which item to pick, and the way to the bin, stay with the rules of `engine/picking`.

This is the **teacher**: it sees the truth of the simulator (place, axes, size and speed of the item). It is not for a robot. The student, which sees the depth of the wrist camera, is not made yet.

## Learn

The world comes from the belt simulator, then `srf_gym` learns in it (needs `mujoco-warp`, `rsl-rl-lib` and a GPU).

```bash
cd tests/openarm-recycling
build/export_pick_world --config artifacts/app.yaml --world configs/worlds/line.yaml --out ml/rl_pick/world/out
cd ml && export PYTHONPATH=$PWD:../../../libs/srf-gym
python -m rl_pick.test_env                  # tests, no GPU
python -m srf_gym.train rl_pick --label first
python -m srf_gym.export rl_pick/runs/<run>/checkpoints/model_N.pt
```

- `world/new_items.py`: a table of sizes that learning never drew, for scores only (`item.table=new_items.txt`).
- `item.scan_share`: how many of the items are scanned real ones (`scan.py`), read from `world/out/scan`.

## Run in the belt simulator

```bash
build/simulator --config artifacts/app.yaml --world configs/worlds/line.yaml --pick --policy policy.onnx
```

The policy moves a joint target 50 times a second. Every step goes through the controller of the arm: the speed limits, the check of the two arms against each other, stopping by itself and E-STOP work as with the rules. The acceleration is limited by the policy side alone (`PolicyReach`): the controller does not check it. The policy learned speed limits of 1.0 to 2.0 rad/s and reads the one in `arms.yaml`.

## Known limits

- Nothing checks the steps of the policy against the belt, the rails and the bins. The rules plan around them, the policy only learned to avoid them.
- The policy does not know that the two arms share the middle. Only the check of the arms against each other keeps them apart.
- The age of what the policy sees is not checked.
- Items collide as cylinders, boxes or, when scanned, convex pieces. They do not bend.

The first two have to be solved before the policy becomes the default. Without `--policy` the rules pick. Three things around them changed with this work: after a refused path the arm first stands still and then plans again, an arm that ended gives the middle back once it stands outside, and a hand waits over the bin until its fingers have opened, not for a fixed time.
