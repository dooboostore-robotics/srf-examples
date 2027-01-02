English · [한국어](README_KO.md)

# rl_recycling

**The recycling robot, with driving it learned.** Switch between the learned policy and the original controller, and compare them. In the simulator only. [See it on the site](https://dooboostore-robotics.github.io/package/srf-examples).

![Sixteen small rooms with a robot, boxes and a target in each; robots that arrive turn green](docs/images/front/hero.gif)

*Learned driving in 16 rooms at once. Green: arrived. Red: failed. Simulation, sped up.*

| Learned driving | Picking comes later | Start here |
|---|---|---|
| Off until you give it a policy you trained and switch it on. When a sensor goes silent, the original controller drives. | The switch for a learned pick is there, the policy is not. It goes straight down for now. | [Starting](#starting) builds the app and opens the web page. It does not connect to a real robot. |

## What is inside

The simulator app of the recycling robot (TurtleBot3 + OpenMANIPULATOR-X). It plugs in learned driving · picking policies (ONNX) and compares them with the original method. It does not connect to a real robot.

## Flow

```mermaid
flowchart LR
    M["mission"] -- "descend goal" --> K["rl_pick"]
    K -- "off · other goals" --> G["move_group"]
    K -- "on" --> A["arm"]
    G --> A
    M -- "path" --> N["RlNav<br/>Controller"]
    N -- "on: policy" --> W["wheels"]
    N -- "off · stale<br/>sensors: RPP" --> W
```

- Driving: when the policy is off or missing, or `scan` · `imu` · `joint_states` are older than `sensor_timeout` (0.35 s), the original controller (RPP) drives.
- Picking: `rl_pick` takes the place of `move_action` and does only one goal itself, the descend. There is no policy yet, so even when on it is a straight descend. Everything else is passed on to `move_action_base` (move_group).
- Stop by a person: **E-STOP** in the window of the viewer that chooses the apps stops the whole robot, takes all torque away (the arm falls), ends every goal and takes no command until the reset; **E-PAUSE** does the same with the torque on ([opencr-srf](../../libs/opencr-srf/README.md#e-stop)). "팔 멈추기" (stop arm) in the Manipulator panel cancels the MoveIt trajectory, ends the mission and stops the wheels it was driving, and locks nothing; without an answer it shows in red "멈췄는지 확인 못 했다" (could not confirm the stop). After both, a person must start the mission again.

| Parameter ([configs/rl_recycling.yaml](configs/rl_recycling.yaml)) | Default |
|---|---|
| `rl_controller_server` `FollowPath.enable` · `policy_folder` | false · none |
| `rl_controller_server` `sensor_timeout` · `hold_current` | 0.35 s · 0.30 A |
| `rl_pick` `enable` · `rate` | false · 20 Hz |
| `rl_pick` `descend_speed` · `max_time` · `release_time` | 0.08 m/s · 6 s · 1.1 s |
| `moveit_planner` `read_esdf_world` | false |

**3D map around the arm** (`moveit_planner` `read_esdf_world`, can be switched while running): every arm path is checked against what the wrist camera has seen, and refused when it would touch something, or when the map is missing or older than 2 s. Space nobody has looked at is passed (`unseen_space: free`). This one switch also starts and stops the `esdf` node; its settings are in the same file. Two things to know:
- The mission does not say what it is about to grasp, so the object itself blocks the hand.
- The descend of `rl_pick` does not go through the planner and is not checked.

## Starting

```bash
examples/rl_recycling/build.sh
examples/rl_recycling/build/rl_recycling --port 9700 --relay          # the app (no window). -h for usage
examples/rl_recycling/run-viz-web.sh                                   # web page http://localhost:8080/
```

World files: `configs/simulator/worlds/recycling-facility.yaml` holds the facility, the bins and the robot with its start (`--world FILE.yaml` for another). Items and boxes are scattered by `--seed`. Edit it by hand or with `srf_simulator_editor FILE.yaml --package rl_recycling_description=configs/robots/rl_recycling_description`.

![Web page: the robot on the saved map, search points and bins](docs/images/viz-2d.png)

The policies are off by default. The driving policy can be switched on only with a lidar (without one the app says why and does not start).
Choose the sensors with `RL_RECYCLING_SLAM_SENSORS=lidar|camera|lidar+camera`.

## Measuring

```bash
# 8 missions (seeds 3000~3007): starts the detection server · app · detector and stops them at the end. Results in <folder>/result.csv
examples/rl_recycling/tools/trial.sh rl 9700 <folder> --mission --from 3000 --count 8 --pick off --nav off --watch <folder>/watch.jsonl
# 30 picks
examples/rl_recycling/tools/trial.sh rl 9700 <folder> --from 2000 --count 30 --pick on
# a box that blocks the way: put at (x, y, heading) 2.5 s after the start and removed at 14 s
examples/rl_recycling/tools/trial.sh rl 9700 <folder> --mission --items 0 --obstacles 0 --count 1 --skill '[{"skill":"goto","marker":"search_12"}]' --boxes "2.5,1.2,0.9,1.0,14"
```

Rounds where `settled` or `reset` is 0 (the scene was not cleared or not put back) are left out of the totals, and the end says how many were left out.
Picks count "held on the first try" and "held including retries" separately. Even the same seed varies from round to round: do not report a difference smaller than the difference between two runs.

## Folders

| Folder | What |
|---|---|
| `engine` | The set of nodes (SLAM · driving · arm · mission), the robot model (`description`), the shape of the body (`robot_body`: computed from the model, no numbers written separately) |
| `controllers` · `nodes` · `policy` | Where the policies plug in: driving (controller plugin), picking (node), running ONNX |
| `simulator` | World · robot |
| `object-detector` · `object-detector-server` | App that finds objects · model server |
| `ml` · `data-make` | Training · making training images ([ml/README.md](ml/README.md)) |
| `artifacts` · `configs` | Mission policy · arm poses · calibration · maps · app settings |
| `viz/web` | The page |

## Boxes

A box is an obstacle that can move. The robot does not push or clear it: when it sees one it goes around; with no way around it stands and waits (`drive.blocked_wait_s`, 20 s); if it is still blocked it puts that goal off until later.
While holding an object, the body counts as longer in front (0.167 m).

## Still switched off

Two lines in `artifacts/rl_recycling/configs/policy/mission/default.yaml`. They are being measured, so the default is off.

- `drive.check_body`: before backing up · turning in place, checks whether the body would newly touch a wall · box, and when there is no room to turn, moves straight forward or back to make room.
- `drive.avoid_items`: treats the objects on the map (except the one to pick now) as obstacles when driving. With no way around it passes through as before.

The app's `--rolling-resistance 0.018` is the resistance of a lying object rolling on carpet (default 0).

## Where it came from

This folder stands alone. It was first copied from the places below and has been changed separately since (changing the originals does not change this).

- `examples/recycling-ws` (commit `e8c642b`): `engine` · `simulator` · `object-detector` · `artifacts` · `configs` · `viz/web`. Clearing boxes · the schedule · the web's VLA page were left out.
- `examples/default-ws` (commit `72699f9`): `engine/ml/onnx_policy`.

The original is still read in one place: `tools/trial.sh` when comparing (`base`), and it uses the original's detection server when `DETECT_SERVER` is not given.
