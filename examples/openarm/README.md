English · [한국어](README_KO.md)

# openarm — the two arms of OpenArm, in srf

An OpenArm v1.0 (two arms of seven joints, each with a gripper) in srf, to look at and to move by hand: [in the simulator](#run-it-in-the-simulator), or [the real arms over CAN](#run-the-real-arms). Both run the same nodes and the same checks; only the device below them is another one.

**The real arms have not been run yet.** What was run: the simulator, and tests with made-up motors.

```mermaid
flowchart LR
  S["simulator<br/>(physics)"] --- N["nodes and checks<br/>(engine/)"]
  C["robot<br/>(motors on CAN)"] --- N
  N -- "joint_states · tf · diagnostics" --> V["viz-web · viz-qt · viz-tui"]
  V -- "goals · E-STOP" --> N
  M["move"] -- "goals" --> N
  P["two iPhones"] -- "Wi-Fi" --> N
```

## What it needs

No ROS node runs here, but ROS 2 has to be installed: `make-config.sh` finds the body of the robot with `ros2 pkg` and `xacro` in the packages `openarm_description` (URDF, meshes), `openarm_bimanual_moveit_config` (SRDF) and `realsense2_description` (meshes of the cameras). Call every script except `run-move.sh`, `run-lifecycle.sh` and the `stop-` ones in a shell with `source <OpenArm workspace>/install/setup.bash`. Without the shape of the arms, `robot` and `simulator` do not start.

| Command | What it does |
|---|---|
| `./run-simulator.sh` · `./stop-simulator.sh` | The arms in the physics of [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator). `PORT=9000` |
| `./run-robot.sh` · `./stop-robot.sh` | The real arms, without torque until a person activates them. `PORT=9000`. `--read-only`: they cannot be activated either |
| `./run-lifecycle.sh` | The state of a node, as `ros2 lifecycle`: `get openarm`, `set openarm activate`, `set openarm deactivate`. `SERVER=127.0.0.1:9000` |
| `./run-viz-web.sh` · `./stop-viz-web.sh` | The viewer, http://localhost:8080/. `SERVER=127.0.0.1:9000` `WEB_PORT=8080` |
| `./run-phone-input.sh` | The simulator and the viewer over HTTPS in one, for the [browser of a phone](#any-phone-or-computer-from-its-browser): prints the address to open. Ctrl-C ends both. `PORT=9020` `WEB_PORT=8443` `BIND=0.0.0.0` `CERTIFICATE=~/.srf/https` |
| `./run-viz-qt.sh` | The viewer as a Qt window. `SERVER=127.0.0.1:9000` |
| `./run-viz-tui.sh` | The viewer in the terminal, also over SSH. `SERVER=127.0.0.1:9000` |
| `./run-move.sh` | Moves some joints from the command line. `SERVER=127.0.0.1:9000` |
| `./run-tests.sh` | The collision check with the shape of the real robot, the arm commands of the page, steering by phone, and the IK of the page (needs `node`). No arms |

`configs/arms.yaml`: body, CAN interfaces, controllers, speed limits, tips. `configs/arms_simulator.yaml`, `teleop_simulator.yaml`: what differs in the simulator (faster; a push of the phone moves the hand). `configs/simulator/robots/openarm_v1.yaml`: motors of the simulator. `configs/simulator/worlds/stand.yaml`: what stands around it. `configs/phones.yaml`, `sensor_stream.yaml`, `teleop.yaml`: [the iPhones](#iphones).

## Run it in the simulator

```bash
./run-simulator.sh
./run-viz-web.sh     # in another terminal
```

A window shows the simulation itself (`--headless`: none). The arms begin hanging straight down, with torque: the real arms begin without.

The motors have the gains of the maker's driver. As on the real arms there is no gravity compensation: the arms stand a few degrees under their target, and the hand a few centimeters.

## Run the real arms

Read this first:

- **Never run on real arms yet.**
- **Ctrl-C lets the arms FALL.** So do `./run-lifecycle.sh set openarm deactivate`, `./stop-robot.sh` and closing the terminal. Hold them first.
- **`kill -9` leaves the motors holding their last target.** Then hold the arms and switch their power off. A `robot` that is started again does not take the torque from them: **Diagnostics** names the motors that are still on, E-STOP lets them go.
- **It does not know about people, tables or anything the hands hold.** It only sees that the arms would touch each other or the body.
- **No gravity compensation.** The arms stand under their target because of their weight.
- **A motor that went off comes on again by itself**, at the place it has when it answers again. Nobody presses anything. So do not switch the power off and on with a hand in the arm while the program runs.

1. **Bring CAN up**, one interface for each arm (`can` in `configs/arms.yaml`: right `can0`, left `can1`). `restart-ms` matters: without it an adapter that left the bus after errors stays off, and no order to let go reaches the arm.

   ```bash
   sudo ip link set can0 txqueuelen 1000 up type can bitrate 1000000 dbitrate 5000000 fd on restart-ms 100
   sudo ip link set can1 txqueuelen 1000 up type can bitrate 1000000 dbitrate 5000000 fd on restart-ms 100
   ```

   No other program may command the motors at the same time, the ROS 2 driver of the OpenArm neither. End `robot` before you start that one: after a `deactivate` it goes on telling the motors to stay off.

2. **Only read.** No motor is switched on or told a target, and the arms take no goals. (An E-STOP still tells the motors to go off.)

   ```bash
   ./run-robot.sh --read-only
   ./run-viz-web.sh     # in another terminal
   ```

   First look at **Diagnostics**: a motor that has never answered is shown at 0, as if all were well. Then move each joint by hand and compare it with the screen: the same joint, the same direction, about the same angle. With the arm hanging straight down each of its seven joints is at about 0.
   **Check that the right arm on the screen is the right arm.** While both arms hang down the program cannot notice that they are swapped. It only notices a joint that is more than 0.2 rad (a finger 10 mm) outside its limits, and it looks only when a joint comes in (at the start), not while you move it. **Diagnostics** names that joint, and no arm gets torque then. At `activate` such a joint is the reason of the refusal: move it inside its limits by hand and activate again. For a joint that comes back later the rest gets its torque by itself as soon as it is inside.

3. **With torque.** Somebody stands next to the arms with a hand on the power switch, and nothing is in their reach.

   ```bash
   ./run-robot.sh                            # reads the joints and waits
   ./run-lifecycle.sh set openarm activate   # in another terminal
   ```

   The arms hold the pose they have at that moment. When a motor does not answer, or the E-STOP is on, they get no torque and the command says why. Then move one joint a little ([below](#move-the-arms)).

4. **To end:** hold the arms, then Ctrl-C. The last line names the motors that did not say that they let go. They may still hold.

The app listens on 127.0.0.1 only. With `--bind` to another address, or with `network.servers`, it does not start unless `network.security` is on: anyone on the network could move the arms. (`--read-only` starts.)

## Move the arms

The OpenArm panel shows for each joint its angle, its load (what the motor gives; yellow above 60% of its limit, red above 90%) and what is wrong with its motor (**E**). Turn on **Move the arms** and drag a slider or type an angle: the arm goes there in short steps. **Home pose** sends both arms to 0° (hanging down) and leaves the grippers as they are. When the straight way would touch the body, the arm first opens to the side and comes down from there. The see-through arm goes ahead on the way, in the tab for the phones too; red for some seconds = there is no way, and the page says what is in it. **Stop the arms** cancels every goal, also one of `run-move.sh`. One page moves the arms at a time, the last one that turned it on.

The Qt window and the terminal have the same panel: the same values, switches and rules. Leaving the panel stops the arms. In the terminal: `↑↓` joint, `o` the same joint of the other arm, `←→` 1° (1 mm), `Shift+←→` 5, `Enter` type a value, `m` move the arms on / off, `Space` stop, `h` home pose (asks when moving is off), `t` torque of the joint, `T` torque of both arms (letting go asks first). The two arms stand side by side when there is room: `[` folds the left column. The tabs **OpenArm** below, where the hand is dragged, and **Move the arms by phone** are in the web and in Qt.

The switch **Torque** for both arms, and **on / off** at each joint, let the torque go and give it back. Letting go takes two presses: **they fall**. Both arms are stopped first, also when another page, a phone or `run-move.sh` moves them. With one joint off only that one gives way, the others hold. Meanwhile that arm refuses goals, and an E-STOP and its reset leave the joint off. When it gets its torque again it holds the place where it is. From the command line: the service `<joint>/set_torque`, and `run-lifecycle.sh`.

The **OpenArm** tab does the same by the hand: each arm has a handle at its TCP. Drag the ball to move it, an arrow to move it along one axis, a ring to turn it. The two orange fingers open and close the gripper: it goes when you let them go, with **Move the arms** on. The see-through arm shows where the joints would go, red = out of reach. Letting go of the ball, an arrow or a ring moves nothing: [srf-manipulation](https://github.com/dooboostore-robotics/srf-manipulation) plans the trajectory there and the bar below shows it. The yellow line is the way of the TCP, and the see-through arm goes along it. The arm goes when you press **Execute** (with **Move the arms** on). **Path** is straight (a joint path when that does not work) or a joint path.

From the command line:

```bash
./run-move.sh --controller left_joint_trajectory_controller --time 3 openarm_left_joint4=1.0
```

rad, fingers in m. The other joints of that controller are told to stay where they are measured. The arm hangs under its target by its weight, so with every goal those that carry weight sink a little more: in the simulator the bent elbow about 5° each time. Name them too if they must not. A plan of the page starts at the measured place too, so the arm sinks a little when it starts. Ctrl-C stops the arm.

- The arm takes `--time` for the way, and its joints arrive together, on the straight way of the joints that was checked for collisions.
- `--time` has to be long enough: at least 1.5 s for each rad, or the goal is refused as too fast.
- A new goal of the same controller takes the place of the one before, from where the arm is. The one before ends as canceled.

**E-PAUSE** and **E-STOP** are in the target menu at the top right. Hold the lit button for 1 s to reset. They are software and need the network and the app: the power switch is the real one.

## iPhones

Two iPhones with the [SensorStream](https://github.com/martijnhabers/sensorstream_driver) app (driver: [iphone-srf](https://github.com/dooboostore-robotics/iphone-srf)) send their camera, depth and motion over Wi-Fi to `robot` or `simulator`, and [steer the two arms](#steer-the-arms-with-the-phones) once a person says so.

A phone does not say which one it is, so each has a port of its own (`configs/phones.yaml`):

| Phone | Port in the app | Topics |
|---|---|---|
| left | 5678 | `iphone_left/…` |
| right | 5679 | `iphone_right/…` |

In the app: **Settings › Network** → Wi-Fi, the address of this computer in the same Wi-Fi (the log of the program says it), the port of that phone. Turn on IMU, and RGB and Depth to see them, then **Start Streaming**. The **iPhone** tab of the viewer shows what comes.

- "waiting for the iPhone" stays: a firewall on this computer may block the port. With ufw: `sudo ufw allow from <your network, such as 192.168.0.0/24> to any port 5678:5679 proto tcp`.
- **Only in a Wi-Fi you trust.** What the phones send is not encrypted, and any device there can connect in place of a phone. While the phones steer, it would steer the arms.

### Any phone or computer, from its browser

The tab **Input** of the web viewer ([browser-srf](https://github.com/dooboostore-robotics/browser-srf)) sends the motion, touches, buttons, camera, microphone … of the device that shows the page to the chosen App, as `<prefix>/…`. A phone has to open the page over https: `./run-phone-input.sh` starts that, with the simulator. Nothing here listens to it yet, so the arms do not move by it, **unless the prefix is `iphone_left` or `iphone_right`**: `<prefix>/imu/data` is then what [steers the arms](#steer-the-arms-with-the-phones) once a person pressed Start.

### Steer the arms with the phones

The node `iphone_imu_arm_teleop` moves the hand of an arm as its phone is **turned**. It begins switched off. Press **Start** in the tab **Move the arms by phone** and do what the page shows, step by step:

1. Take the phone in the hand, any way round, and hold the elbow at a right angle. The page counts 5 s.
2. Raise the phone by 30°. From this the node learns where ahead is.
3. Lower it again. From now on the arm follows.

Lowering instead of raising turns front and back round: stop and start again.

From the command line: `./run-lifecycle.sh set iphone_imu_arm_teleop activate` (`deactivate`: the arms stop).

| The phone | The hand of the arm |
|---|---|
| front up, down | goes up, down |
| turned left, right | goes left, right |
| any turn | turns with it |
| pushed ahead or pulled back, within 1 s, then held still | goes as far, **after the phone stands still** (`push`: on in the simulator, off on the real arms until it was measured with real hands) |
| carried slowly, sideways, or for longer | **does not move**: the motion sensor of a phone tells how it is turned, not where it is |

The hand moves as if it were at the end of a forearm of `reach` (0.5 m).

- Once started the arms follow until they are stopped. One phone is enough, and a phone may be connected later: an arm without a phone stands and waits.
- **What you see:** the point is where the phone wants the hand, the see-through arm is where the joints go, the line is the way of the hand. Blue: it goes there. **Red: it cannot go further**, because of its length, a joint limit, the body or the other arm.
- **The point never goes past what the arm can reach.** Turn the phone back and the arm comes back at once. The turn beyond the end is forgotten, so phone and arm no longer match as they did at the start: stop and start again to match them anew.
- **Close to the body or the other arm** it slows down (`near_speed` in `configs/teleop.yaml`, 0.4 rad/s; the tab says so), then stands 30 mm before it. Where it is nearer already, it may only move away. When the arm refuses a step, it goes back to where it was 0.25 s before.
- **Sensitivity** (how many times the turn of the phone) and **top speed** are sliders in the tab, also while the arms move: the service `iphone_imu_arm_teleop/set_parameters`. Top speed begins at 0.8 rad/s on the real arms and at 2 rad/s in the simulator, and goes up to 0.99 of `limits`. Only up to 2 rad/s was tried, in the simulator.
- The grippers are not moved by the phones.
- **When a phone is lost** (silent for 0.3 s, or its orientation jumps) only its arm stands and waits, and goes on by itself when the phone is back, from where the phone and the arm are then: what was turned meanwhile does not reach it. After a turn of more than 150° it counts anew from there.
- **It is off, both arms stand, and only a person switches it on again** after **Stop** in the tab, **Stop the arms**, switching **Move the arms** off, E-PAUSE, E-STOP or a joint without torque; when the slider or `run-move.sh` takes an arm; and when the arms say nothing for more than 1 s. The reason is in the tab, in the log and in Diagnostics.
- An arm sags under its weight a little further each time it is switched on, as with `run-move.sh`.

## What is refused

A goal is looked at before it starts, and refused with the reason. The viewer looks at a plan for collisions already before it shows it.

- The joints are not exactly the ones of that controller, a value is not a number, the times do not grow or go beyond 600 s.
- A joint goes outside its limits (URDF), or faster than `limits` (1 rad/s, finger 0.1 m/s; joints in the simulator 5.4 rad/s, `configs/arms_simulator.yaml`). A point at 0 s is not where the arm is. The last point does not stand still.
- It is not known where a joint is.
- **Collision**: on the straight way of the joints through the points, the two arms come closer than 30 mm to each other or to the body (shoulder and upper arm to the body: 8 mm), or an arm touches itself. The other joints are taken to stand where they are.

While the arms move, the same is looked at in every cycle, for what the motors would be told and for where they are, with a gap of 12 mm (shoulder and upper arm to the body: 4 mm). It also looks 0.05 s ahead at the present speed, because the arms do not stand still at once. When something comes closer, **the arms stop by themselves: E-STOP level 1**. This also catches two arms that go at the same time. Diagnostics shows the reason.

Known are only the collision shapes of the URDF: **arm against arm, and arm against body**. Parts that are too close already may move apart, not closer (by the 4 mm the shapes are measured in, and again after each reset). Parts that touch have to come apart within about 2 cm of way. So an arm that leans on the other one can still push it that far, and close to a shoulder or an elbow that is strong: **no hand between the arms**. If no way is taken, move the arm by hand with level 0 on.

## What happens when

| What happens | The arms |
|---|---|
| **E-PAUSE** (level 1), or they stopped by themselves | stand still with torque, the grippers keep their grip. Goals end with the reason, and new ones are refused until the reset |
| **E-STOP** (level 0) | **fall**, the grippers let go |
| A step of a slider is refused, or the arms stop while a slider moves them | the slider is over and the page says why: nothing goes on by itself after a reset |
| Reset | stay where they are until a new goal. After level 0 the torque comes back where they fell, and that reset is refused while a motor is silent. Arms that are not active get none |
| `./run-lifecycle.sh set openarm deactivate` | **fall**. Goals end with the reason, and new ones are refused until `activate` |
| `robot` ends: Ctrl-C, `./stop-robot.sh`, its terminal is closed | **fall** |
| `robot` is killed (`kill -9`), or the computer hangs | **the motors hold their last target**, and no E-STOP reaches them: power switch |
| A CAN cable or adapter is out | nothing reaches the motors of that arm, **not the E-STOP either**: power switch |
| A motor does not answer for 0.1 s, reports a fault, or another program commands it | the trajectories of both arms end, and no goal is taken until all motors answer. The other motors hold |
| A motor that was off answers again | **gets its torque again by itself**, at the place it has then. Not while level 0 is on or the arms are not active |
| **Stop the arms**, Ctrl-C in `run-move.sh` | stop |
| The web page is closed, or you switch to another tab of the browser, while a planned trajectory goes | stop after about 0.5 s without a word from the page |
| The page is closed while a slider moves the arm | finish the step that was sent last, at most 0.5 s of way: in the simulator they stood after 0.8 s |
| A viewer (web, Qt, terminal) hangs for more than 1 s and comes back | have stopped by then. **Move the arms** is off, and nothing goes on from where it was |
| The viewer program (`run-viz-web.sh`, `run-viz-qt.sh`, `run-viz-tui.sh`) or `run-move.sh` ends or is killed while the arm goes | stop, in the simulator within 0.3 s (measured with the web viewer and `run-move.sh`) |
| The network between them and the arms breaks without a word (a cable is pulled) | **go on until the connection counts as lost, up to about 10 s**: mostly to the end of the goal. The E-STOP of that page does not reach them either: power switch |

The rows about the real arms are what the code does and what the tests with made-up motors show, not what was seen on an arm.

## Good to know

- This robot has no `base_link`; its root is `world`. The fixed frame of the viewer, `map`, is put there.
- The meshes are not in this repository. The visual ones (`.dae`) are large: the arms are complete a few seconds after the page or the Qt window opens.
- The viewer plans: one planner node for each arm named under `tips` in `configs/arms.yaml`. The page finds the joints of the goal (`openarm-srf/viz/web/front/ik.ts`).
- The screens of the arms are in [openarm-srf](https://github.com/dooboostore-robotics/openarm-srf#viewer-plugins) (`viz/`), for the web, Qt and the terminal. Here are the `main` of each viewer and the tab **Move the arms by phone**, because its node (`engine/nodes/`) is here.
- `robot` and `simulator` have the same port. For both at once: `PORT=9010 ./run-simulator.sh` and `SERVER=127.0.0.1:9010 ./run-viz-web.sh`.
