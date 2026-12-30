English · [한국어](README_KO.md)

# manipulator — an arm for testing srf-manipulation

One OpenMANIPULATOR-X fixed to a bench, with a D435 at the wrist. It compares the four planners, swaps reinforcement-learned policies while running, and finds an arm's physical values from a recording. It has not been run on a real arm yet.

```mermaid
flowchart LR
  C["wrist camera"] --> M["3D map"]
  M --> P["four planners"]
  P --> T["trajectory<br/>controller"]
  R["trained policy<br/>fast · gentle"] --> L["rl_reach<br/>controller"]
  T --> S{"switch_<br/>controller"}
  L --> S
  S --> A["arm"]
```

## Run

| Command | What it does |
|---|---|
| `./run-simulator.sh` | The simulator window: a bench with four objects. Move the arm by hand in the tab on the right |
| `./run-viz-web.sh` · `./run-viz-qt.sh` · `./run-viz-tui.sh` | Viewers. In the MoveIt tab, press "Look around" first, then set a goal and send it |
| `./run-compare.sh` | Compares the four planners on eight benches with different objects (about 10 minutes, no window) |
| `./run-swap.sh` | Sends the same goals while swapping the controller and the policy (about 2 minutes, no window) |
| `./run-twin.sh` | Records an arm with hidden physical values and finds them (about 3 minutes, no window) |
| `./run-tests.sh` | Tests |
| `./run-real.sh` | A real arm (OpenCR · RealSense). Not run yet |

The arm has to look around once after it starts. It does not know about objects that are not in the 3D map (`unseen_space: free`): a fixed arm cannot see the area around its own base, so blocking unseen space refuses almost every goal.

## The four planners

The same 29 ways (`./run-compare.sh`, 2026-12-27, simulation with depth noise):

| Planner | Arrived | Refused | Missed | Touched | Planning | Motion |
|---|---|---|---|---|---|---|
| straight, without the map | 23 | 0 | 7 | 11 | 1 ms | 2.6 s |
| `CartesianPlanner` | 10 | 19 | 0 | 0 | 45 ms | 3.2 s |
| `JointSpacePlanner` | 10 | 19 | 0 | 0 | 45 ms | 2.7 s |
| `RRTConnectPlanner` | 19 | 9 | 1 | 1 | 68 ms | 3.3 s |
| `TrajOptPlanner` | 20 | 9 | 0 | 0 | 453 ms | 3.7 s |

The row without the map has 30 ways. The two straight planners only check the map and refuse when the way is blocked. The last two find a way round.

`arrived`: the joints ended within 0.05 rad · `refused`: the planner said there is no path · `touched`: contact seen by the physics engine (ground truth). A way whose start pose is already blocked or touching is not counted. Some goals are inside an object, so refusing is often the right answer.

Fast-forwarding the simulator (4×) puts the pictures and the arm pose out of step, and objects that do not exist appear in the 3D map. So `run-compare.sh` runs at normal speed.

## Swapping policies in the controller

`rl_reach_controller` is a srf-control controller that takes the same place as the trajectory controller. How to train, and what a policy folder is: [ml/README.md](ml/README.md).

```text
controller_manager/switch_controller   start [rl_reach_controller]  stop [joint_trajectory_controller]
parameter controller_manager · rl_reach_controller.policy = <folder>   changes only the policy, while it runs. A folder that cannot be read is refused and the old policy stays
topic rl_reach_controller/target_pose  (PoseStamped, base_link)        where the fingertip should go
```

Switch back to the trajectory controller before using MoveIt again: MoveIt does not stop another controller that is running.

The same 20 goals, one after another in one app (`./run-swap.sh --seed 2`, simulation):

| Who | Arrived | Fingertip error | Angle error | Time | Fastest joint |
|---|---|---|---|---|---|
| MoveIt (JointSpace) | 6 / 20 | 6.8 mm | 1.8° | | 0.62 rad/s |
| `fast` | 15 / 20 | 3.6 mm | 2.1° | 1.6 s | 1.35 rad/s |
| `gentle` | 16 / 20 | 2.7 mm | 1.3° | 2.5 s | 0.75 rad/s |
| MoveIt again | 6 / 20 | 6.8 mm | 1.8° | | 0.62 rad/s |

Arrived = fingertip within 5 mm and pitch within 3°. MoveIt's error is the arm sagging under its own weight: a trajectory sends joint angles as they are, while the policy looks at the measured fingertip and corrects. The policies know nothing about objects. Use them on an empty bench only.

## twin: finding the arm's physical values

One table, [twin/physics.hpp](twin/physics.hpp), holds 21 values: motor strength, friction, mass, joint zeros and delays. `twin_truth` draws hidden values from a seed, moves the arm and records it; `twin_calibrate` finds the values from the recording alone (`srf_twin::fit_arm`); `twin_score` checks them on a motion that was not used for finding.

| Hidden arm | Fingertip difference before (median / 95 %) | After |
|---|---|---|
| seed 1 | 1.13 / 3.15 mm | 0.47 / 1.14 mm |
| seed 2 | 1.12 / 3.38 mm | 0.11 / 0.27 mm |
| seed 3 | 1.55 / 3.50 mm | 0.42 / 0.97 mm |

The result, `artifacts/twin/<seed>/found.yaml`, is a physics file of the simulator: `./run-simulator.sh --physics artifacts/twin/2/found.yaml`. `./run-swap.sh` takes `--physics` too. On the arm of seed 2, `fast` arrived 13 / 20 (7.9 mm) and `gentle` 15 / 20 (3.8 mm): the policies were trained on the ordinary arm, so they do a little worse.

- Some values cannot be told from the recording. `report.txt` marks them "가릴 수 없음" (cannot tell). Of the command and status delays only the sum is known.
- There is no program yet that plays the motion on a real arm, so this has not been tried on one.
- The live copy that follows a real robot (`srf_twin::LiveTwin`) needs a lidar, so it cannot be used for this arm.

## Folders

The same shape as the other apps ([the same folders in every app](../../README.md)). Only here: `engine/controllers/` the policy controller · `engine/policy/` reads policy folders · `twin/` · `tools/` (compare · swap). `configs/robots`, `configs/worlds`, `engine/description` and `firmware` are this app's own deliberate copies.

It builds without ONNX Runtime; only the policies stay off (macOS: `brew install onnxruntime`, elsewhere `-DONNXRUNTIME_ROOT=`).
