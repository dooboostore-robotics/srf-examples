English · [한국어](README_KO.md)

# physical-ai-ws

**Move one robot by hand. The other does the same.** And all of it is recorded, to teach a robot with later. [See it on the site](https://dooboostore-robotics.github.io/package/srf-examples).

```mermaid
flowchart LR
    H["a person's hand"] --> L["leader robot<br/>torque off"]
    L -- "joints · wheels<br/>torque state" --> K["leader_link<br/>receives only"]
    K --> F["leader_<br/>follower"]
    F -- "arm command" --> A["follower arm"]
    F -- "wheel command" --> M["twist_mux<br/>collision monitor"]
    M --> B["follower wheels"]
    A --> R[("run.mcap")]
    B --> R
```

| One file for everything | A twin as well | Start here |
|---|---|---|
| Joints, wheels, camera and commands of the follower go into [one recording](#recording-and-replaying). | A simulated copy is tuned until it moves like the robot. Where that made it better, and where worse: [Measured](#measured). | [Trying it](#trying-it-simulator) uses a made-up hand in the simulator. It has not run on real robots yet. |

## What is inside

A workspace where a person moves a leader robot by hand, a follower robot copies it, and the whole thing is recorded. The recordings are for imitation learning later. The layout is the same as [multi-control-ws](../multi-control-ws) (`engine/` · `simulator/` · `viz/web` · run scripts).

- Robot = the robot of [recycling-ws](../recycling-ws): a TurtleBot with OpenMANIPULATOR-X and a RealSense D435 on the wrist (link5). The body description (`configs/robots/`), the robot settings (`configs/simulator/robots/`), the gripper masks (`configs/`) and the firmware are this workspace's own copies: change them here.
- **Leader** = that robot, with the torque of arm and wheels off, moved and pushed by a person. **Follower** = one more of the same robot.
- Robot name = App name (`leader` · `follower`). Real robot and simulation run the same engine code (only the OpenCR · LDS-03 · RealSense devices are swapped).
- Checked only in simulation so far; it has not run on real robots yet.

## Flow

The states of following (off → aligning → 1:1 → holding) and the safety rules: [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop/blob/main/docs/architecture.md#states). The flow between real robot and copy is [below](#real--copy).

![The web's camera tab: wrist cameras of the follower (top) and the leader (bottom). Color · depth · points](docs/images/web-camera.png)

## Trying it (simulator)

```bash
./run-simulator.sh --hand arm                              # a fake hand picks once, with the arm only
./run-simulator.sh --hand approach --record run.mcap       # pushes in from 0.5 m behind and picks + recording
./run-viz-web.sh                                           # http://localhost:8080/ — both robots in the 3D map · cameras
./run-tests.sh
```

To see both robots together in the web, choose "대상으로" (make it a target) for both leader and follower in the Apps tab and press "3D 맵 열기" (open 3D map). With two targets, teleop goes to both as well.

![3D map: the follower in front of the desk, the leader beside it, and the points the wrist camera sees](docs/images/web-3d.png)

## On and off

Arm and wheels are switched on separately. Both start off. **When the arm torque goes off, the arm drops, so hold it.**

```bash
set=./build/physical_ai_set                                          # ./build.sh tools
$set --server 127.0.0.1:9000 arm/set_torque false                     # leader: let the arm go
$set --server 127.0.0.1:9000 wheel/set_torque false                   # leader: let the wheels go (only when pushing)
$set --server 127.0.0.1:9001 leader_follower/enable_arm true          # follower: follow with the arm
$set --server 127.0.0.1:9001 leader_follower/enable_base true         # follower: follow with the wheels
```

| | Arm | Wheels |
|---|---|---|
| On | Aligns slowly to the leader's pose, then follows 1:1 | Follows the velocity of the leader's body. Does not match the position |
| Refused | When the leader's torque is on or unknown, or this robot's torque is off (the answer says why) | The same |
| The leader's values stop for 0.2 s, or the OpenCR drops out | Holds where it is; when they come back it starts again from aligning | Goes to 0 at once and switches off. Must be switched on again |
| Off | Holds its place (torque stays as it is) | 0 at once |
| This robot's E-STOP or E-PAUSE is on | Switches off; the arm falls (E-STOP) or holds its place (E-PAUSE). Refused until the reset, then switched on again by a person | 0 at once, the same |

State and reason appear on the follower's `leader_follower/state`. Wheel commands go through twist_mux (teleop from the viz wins), and collision_monitor stops the robot when something is within 6 cm in front.

The torque state is the last value that was sent (the firmware does not report it). When the OpenCR reconnects it becomes "unknown", so call `set_torque` again.

### Settings

It reads `artifacts/<robot>/configs/app.yaml`. The robot that has `configs.leader_follower` is the follower ([leader_follower.yaml](artifacts/follower/configs/leader_follower.yaml): the leader's address + node parameters).

| Parameter | Default | |
|---|---|---|
| `align_speed` · `align_gripper_speed` | 0.3 rad/s · 0.01 m/s | How fast it aligns |
| `align_tolerance` | 0.1 rad | 1:1 once the follower's measured joints are within this |
| `max_joint_speed` · `max_gripper_speed` | 1.4 rad/s · 0.1 m/s | |
| `lower_limits` · `upper_limits` | OpenMANIPULATOR-X stock values | joint1 to 4 · gripper |
| `gripper_closing` | 0.005 m | When the leader's gripper closes beyond this, squeeze all the way |
| `max_linear_speed` · `max_angular_speed` | 0.22 m/s · 1.0 rad/s | |
| `max_linear_accel` · `max_angular_accel` | 1.0 m/s² · 4.0 rad/s² | Not used for stopping (drop-out · switching off) |
| `linear_deadband` · `angular_deadband` | 0.005 m/s · 0.03 rad/s | Slower than this is 0 |
| `leader_timeout` | 0.2 s | |

## Recording and replaying

`--record FILE.mcap` (simulator and real robot) puts the topics of the follower App into one file: `leader/joint_states` · `joint_states` (both with wheel speeds) · `arm_joint_command` · `cmd_vel` · `odom` · `scan` · `arm/torque_state` · the camera's color · depth · `camera_info` · `desk_camera/color/image_raw` · `tf` · `tf_static` · `robot_description` · `leader_follower/state`. Look at it with `srf bag info` · `export`.

```bash
./build/physical_ai_replay run.mcap        # feeds the recorded commands to the simulated follower at the same pace and prints how differently joints · wheels moved
```

A recording of real robots gives the difference between real and simulated. Objects are placed at fixed positions, so trust the numbers less where the robot touches an object.

### World files

The world is in `configs/simulator/worlds/`: `desk.yaml` for the simulator (`--world FILE.yaml` for another), `room.yaml` and `desk-room.yaml` (and `…-seams.yaml`) for the real role and its copy. They are put together from `configs/simulator/worlds/parts/` (floor, walls, seams, desk, robots). Change the file, save it and start again: that is what appears. Edit it by hand, or with the editor, where things are dragged (built with `srf-simulator`). The fake hand (`--hand`) knows the desk and puts the robots in front of it itself: if the desk moves, change `simulator/operator.cpp` too.

```bash
srf_simulator_editor configs/simulator/worlds/desk.yaml --package physical_ai_description=configs/robots/physical_ai_description
```

## Real ↔ copy

This makes a simulation (the copy) that moves exactly like the real robot. There is no real robot yet, so a simulation whose physical values are secretly off plays the real one (truth). Only the topics and recordings a real robot would have pass between the two. The engine that matches and follows is [srf-twin](https://github.com/dooboostore-robotics/srf-twin); this app runs it and lets you check by eye.

```mermaid
flowchart LR
    T["plays the real one<br/>truth :9310"] -- "two recorded motions" --> C["matching<br/>calibrate"]
    C --> Y["found.yaml<br/>fit.json"]
    Y --> W["the copy<br/>twin :9311"]
    T -- "commands · joints<br/>· scan" --> W
    W --> D["difference<br/>° · mm"]
```

```bash
./run-twin.sh                      # left "real" · right "copy". Drive in the left window with W A S D and the arm sliders
./run-twin.sh --demo approach      # approaches and picks by itself (curve = a curved path)
./run-twin.sh --seed 102           # a real one with other hidden values. The first time it runs the matching (3–13 min)
```

![Left "real", right the copy: the difference after driving a curved path](docs/images/truth-twin.jpg)

The copy's window shows the difference to the real one before and after matching (joints ° · fingertip mm · wheels ° · body position mm · °). The body position is measured with the lidar, so the real one must stand still for about 1 s at the start. The menu below the window changes what is shown: matched copy · unmatched copy · mirror (draws the values measured on the real one as they are).

| Program | |
|---|---|
| `physical_ai_truth --seed N --answers DIR` | Plays the real robot. `--live` = window · real time, `--motion arm --record FILE` = one motion, fast, without a window |
| `physical_ai_twin_calibrate --robot NAME --arm FILE --base FILE --out DIR` | Finds 30 physical values from recordings of two fixed motions. `found.yaml` · `sigma.yaml` · `fit.json` (values and uncertainty in one, read by the randomization in training. It records the name given with `--robot`, so you know which robot was measured) · `report.txt` (values the recording cannot tell are marked "가릴 수 없음", cannot be told). Ends as a failure when the residual is large |
| `physical_ai_twin --found FILE --server HOST:PORT` | The copy. Only receives from the real one's App |
| `physical_ai_twin_score` | Scoring. The only one that reads the hidden values (a test fails if the matching opens that folder) |

The Apps of truth · twin · simulator can be reached only from this PC (127.0.0.1). To connect from another device, give `--bind 0.0.0.0`. `network.security` in app.yaml decides who may connect: now `false` (during development, anyone), with `true` only the Apps written in `network.clients`. One answers folder (`--answers`) belongs to one real robot; it stops when another seed tries to use it.

Overlaying them in the web: `./run-viz-web.sh` → "대상으로" (make it a target) for both truth and twin in the Apps tab → "3D 맵 열기" (open 3D map). Only the real one listens to teleop. The web's positions are counted from the wheels, so differences from the body slipping do not show.

Once there is a real robot, record the same two motions with `--record`, match, and connect with `./run-twin.sh --server HOST:PORT --found FILE`. There is no program yet that sends those motions to a real robot.

Not working yet: turning a room scanned by the robot into the simulated world (`physical_ai_map_world`) is an experiment and did not reach its pass line (depth compared with the real one: median 7 cm, goal 3 cm). `./build.sh all` does not build this program.

## Measured

All between simulations, on a laptop. **Not measured on real robots yet.**

### How well the copy follows the real one (2026-12-23)

8 real ones with different hidden physical values (seeds 201–208), scored on motions that were not used for matching. Median of the 8. Measured with a robot that had no wrist camera (12-23); it is being measured again with the camera on.

| | Typical values | After matching | Improved |
|---|---|---|---|
| Curved path: where the body ended | 81 mm · 4.9° | 8.9 mm · 0.38° (worst 26 mm) | 8 / 8 |
| Approach and pick: where the body ended | 16 mm | 2.8 mm | 8 / 8 |
| Pick: arm joints, RMS | 0.24° | 0.11° | 8 / 8 |
| **With an effect the model does not have**: curved path, body | 623 mm | **669 mm (worse)** | 2 / 8 |
| One matching | | 3–13 min (4 threads) | |

### Leader → follower

There is no measurement with kept evidence yet. `./build/physical_ai_trial` prints pick success · arm delay · drift for 8 seeds.

- The wheels do not match positions, so the drift adds up. It is assumed that the person watches the follower and corrects.
- The seeds of the simulation change only object positions · the error in placing the robots · how fast it is pushed. The physics is always the same, so the drift hardly changes between seeds. On real robots it will scatter more.
- The stiffness of wheels with the torque off (0.05 N·m·s/rad) is not a measured value.

## Cameras

| | Topic | Default |
|---|---|---|
| Wrist D435 (each robot) | `camera/color/image_raw` · `camera/depth/image_rect_raw` (5 Hz) · `camera/depth/color/points` (5 Hz), position from TF | On. `--no-camera` switches it off |
| One standing beside the desk | `desk_camera/color/image_raw`, its position is not in TF | Off. Simulator `--desk-camera`, real robot `configs.desk_realsense` in app.yaml |

While running, switch with the parameters `enable_color` · `enable_depth` · `pointcloud` of the `realsense` node. No node takes the point cloud yet, so floor alignment · body-box filtering (depth_processor of recycling-ws) are not attached.

## Real robots

Not run on real robots yet. Only that the program below runs to the end with two fake OpenCRs (which imitate just the serial line) was seen.

```bash
./build.sh robot
./build/physical_ai_robot --name leader   --config artifacts/leader/configs/app.yaml   --opencr /dev/opencr
./build/physical_ai_robot --name follower --config artifacts/follower/configs/app.yaml --opencr /dev/opencr --record run.mcap
```

When switching on for the first time: lift the wheels off the ground, clear the space around the follower's arm, and switch on the arm only at first. The wheel signs are assumed to be the same as on the recycling-ws robots (pak · pa23). The settings of the wrist camera are in [realsense.yaml](artifacts/follower/configs/realsense.yaml).

## Folders

```
configs/      app.yaml · robots/ (one file per robot) · worlds/ · gripper masks
engine/       engine (the set of nodes) · description/ (URDF, SRDF, meshes) · (the leader_follower node is in srf-teleop, the torque nodes in opencr-srf)
real/         main: the program on the robot
simulator/    simulation (world + two robots) · robots/ (the one held by hand) · operator (the fake hand) · trial · replay · world/
tools/        trial (table of numbers) · replay (replaying a recording) · set (switching services on and off)
twin/         what is run: truth (plays the real one) · twin (the copy) · calibrate (matching physical values) · score (scoring) · map_world (scanned room, an experiment). The engine is srf-twin
tests/        leader link · physics simulation (the safety rules of following are in srf-teleop, the matching computation in the tests/ of srf-twin)
viz/web/      web viz with only existing plugins attached
firmware/     the OpenCR board's program
artifacts/    settings per App
```

The two robots use the same topic names, so connecting their Apps directly would mix `cmd_vel` · `tf`. That is why the follower contains a small separate App that sees only the leader (`leader_link`). This App publishes nothing.
