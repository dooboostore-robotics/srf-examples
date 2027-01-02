English · [한국어](README_KO.md)

# chameleon: four arms that walk

Four ROBOTIS OpenMANIPULATOR-X as legs on the plates of a TurtleBot3 Waffle Pi. Nothing is drilled or cut: stock parts, put together in another way, plus one printed camera mount and a basket folded from paper. The closed grippers are the feet. A chameleon walks like this: four legs, and each foot is a pair of tongs.

It stands, walks in every direction, turns, sits down, takes poses, makes a map, drives to a goal, and picks a thing up with a front leg and puts it on its back. **So far only in the simulator: no real one has been built.**

## Run it

```bash
./run-simulator.sh     # a window: the chameleon stands up
WORLD=configs/simulator/worlds/arena.yaml ./run-simulator.sh   # or on a track with narrow passages, a can at its far end
WORLD=configs/simulator/worlds/stairs.yaml ./run-simulator.sh  # or a rail, bricks and stairs: only hold W
./run-viz-web.sh       # in a second terminal, then open http://localhost:8080/
./build.sh tests && ./build/chameleon_tests
```

In the web viewer: W A S D walks, U O walks sideways while it looks ahead, I K raises and lowers the body while it stands (the keys of the drone teleop), E-STOP is in the menu of the targets, a goal is set on the map. **SLAM** → Make the map by itself: it goes to the places it has not seen yet until the map is complete; save and load it in the tab **Map**.

The tab **Legs**:

| | |
|---|---|
| Stand up, Sit down | |
| Feet at a time | **2, crosswise** (the default): up to 37 cm/s while a person drives and has room, otherwise in short quick steps. **1**: three feet always stand, 4.5 cm/s. Commands below 4 cm/s, as when it goes up to a thing, are walked one foot at a time in both: so slow, two feet step on the spot and slide |
| Stance | **Wide**: the feet out to the corners. **Narrow**: ahead of and behind the body, like a horse, 42 cm wide and not 57. **Automatic** (the default): narrow while something is beside it or it comes to a passage, the earlier the faster it walks |
| Step length | Each way of walking has its own: 2 to 26 cm with two feet (22 at first), 2 to 16 cm with one (6 at first). Long steps are walked like a lizard: joint1 sweeps the leg from front to back, the body is 17.5 cm high, and a foot lands on the side to which the body tilts (IMU). Sideways at most 14 cm, diagonally 11. Beside a wall or a box it draws the legs in, goes lower and takes short steps, by itself |
| Step, speed and legs now | What it does at this moment, from the joints. It is less than what is set: near walls, while the navigation drives, or when a board would give too much |
| Speed in the tab Teleop | The web goes up to 37 cm/s, but starts at 18: press Q (or use the slider) to walk faster |
| Walking speed | How fast the feet move, 30 to 100 % |
| Pick up | Drive until the thing stands at most 1.5 m in front, then press it. It walks up, tilts its body until the thing is in the middle of the camera picture (low: front down, back up; high: the other way round), measures it, and takes it with the front leg on the side where the thing is while the other three carry the body. For things that stand alone on the floor, 2 to 6.5 cm wide and 5 to 15 cm high. It finds them by their shape in the depth picture: what they are, it does not know |
| Put on the back | Into the basket; then it walks on four legs again. With a thing in the hand it cannot walk |
| Poses | Stand tall, lie low, look down, look up, lean and twist to both sides |
| Shows | Wave, salute, push-ups, shake |
| Dances | Retro pop, ballad, band, Latin pop, EDM, and a wiggle with the feet where they are. Each has its own tune in the manner of K-pop, in two parts, from the buzzers of the two OpenCR |
| On the floor | It lies down and all four arms are free: ripple, swim, superman, bird, crab. With their own tunes too |
| | All of them end by themselves; **Stop**, walking or another pose ends them sooner |
| Table of joints | The angle and the load of each joint. The load is the current that the motor tells. A full bar is 2.3 A, a motor that is blocked. Yellow from half of that, red from three quarters |
| Sliders | Height 6 to 21 cm, tilt up to 40 degrees (to a side 31), twist up to 25: as far as the legs reach and the body stays off the floor. Most of all it tilts at 14 cm |

**Over steps, not finished.** It does not get over them reliably: on 2027-01-02 the tests of it (`tests/test_climb.cpp` and `mission_it_gets_over_everything…`) did not pass, it stood in front of the step for minutes. What follows is what it is made for. Only walk straight on. What the depth camera sees of the floor ahead it remembers, in squares of 1 cm, so that it still knows it when its feet are there and the camera looks over it. In front of a step it stands, looks down, and then puts one foot after the other on places that are flat and wide enough; each foot feels for the floor by the joints, which stop going down. It is slow: about a minute for a metre.

| Made for | |
|---|---|
| A step up or down, a rail, things on the floor | up to **10 cm** |
| Stairs | 10 cm each, with treads of at least 40 cm. Ordinary stairs (17 cm high, 28 cm deep) are too high and too narrow for it |
| Anything higher or deeper | it stops before it and says why, in the tab **Legs** and the topic `diagnostics` (Walk) |

Only when a person drives ahead: the navigation goes around such things, sideways and backwards it does not look at the floor.

**A learned walk, not finished.** In the tab **Legs**, **Policy** chooses who moves the legs: the algorithm above (default), or the network that [ml/rl_walk](ml/README.md) has learned (`artifacts/ml/rl_walk/`, in C++ with ONNX Runtime). It walks forward only; for everything else the algorithm takes over, on even ground. In its training world it gets over steps of 4 cm in 88 % of the tries, of 7 cm in 37 %, of 10 cm in 2 %, and it falls often. Not for the real one yet.

While the navigation drives, it steps aside by itself from what is nearer than 8 cm to its feet: the navigation steers like a car and would stand there. What is near it takes from the local costmap and not from the lidar, whose view its own legs block just there. The fingers of a foot are 2 cm apart: it stands better on two points than on one.

To walk it gets level by itself. While it is tilted nothing goes into the map.

## Parts

| Part | Number | From |
|---|---|---|
| OpenMANIPULATOR-X | 4 | |
| Waffle plate | 16 | a Waffle Pi has 24 |
| Plate support M3x45 | 10 | a Waffle Pi has 10 |
| OpenCR 1.0, 11.1 V battery LB-012 | 2 each | 1 in each Waffle Pi |
| Raspberry Pi | 1 | |
| LDS-03 lidar | 1 | |
| RealSense D435, mount `D435_A1_PLA.stl` | 1 | to print, from [SpartaPA/waffle-mpx-lyrical](https://github.com/SpartaPA/waffle-mpx-lyrical) (design/, Apache-2.0) |
| Basket | 1 | folded from paper, 95 x 95 x 60 mm inside |

So the parts of two TurtleBot3 Waffle Pi and four arms. Estimated 4.3 kg: weigh it, and change the mass in the URDF.

## Put it together

```text
   from above                                    from the side
        RL           FL
       ┌───────┬───────┐                          basket lidar
       │ [arm] │ [arm] │  outer plates             ▐▌   ▄▄
       ├───────┼───────┤                        arm ═════════ arm   upper layer, 8 waffle plates
       │    [bsk] (l)  │═▌ camera                 ▓▓ ▒▒ ▓▓  ═▌ camera   2 OpenCR, 2 batteries, 1 Raspberry Pi
       ├───────┼───────┤                        ═══════════════   lower layer, 8 waffle plates, 45 mm below
       │ [arm] │ [arm] │  outer plates
       └───────┴───────┘
        RR           FR            front →
```

1. Two layers of 8 waffle plates, joined as in the Waffle Pi, with ten 45 mm supports between them.
2. An arm goes on each of the four **outer** plates, square to the plate, looking away from the body: middle of the plate, the middle of its foot 36 mm from the long edge. That is the place ROBOTIS uses for the arm of the TurtleBot3 Manipulation. An arm cannot be bolted on a corner turned by 45 degrees: the corners are cut and the four bolts (40 x 22 mm) only fit square. The legs reach the corners by turning joint1.
3. Between the layers: the two OpenCR **side by side, both facing ahead**: the left one drives the left legs (FL, RL), the right one the right legs (FR, RR). Their middles are 20 mm in front of the middle of the body and 40 mm aside. Ahead is the short edge with the power switch and the battery socket. Then micro USB points back, and the DYNAMIXEL sockets of both boards are on their left edge. Behind them the Raspberry Pi in the middle and a battery on each side of it. One OpenCR cannot feed four arms: its 12 V output gives 4.5 A. In the simulator a board stays under 4.5 A whatever it does, and the tests fail above that.
4. The lidar on the upper layer, its middle 50 mm in front of the middle of the body. Its beam has to be 27 to 34 mm above the plate: lower it meets the arm bases, higher the motors of joint2. Measure it. The app leaves out what the lidar meets of its own legs and basket, where TF says they are; in the web they are yellow. What the basket and the legs hide from it is a third of the way around: nearly 100 degrees behind, and 15 to 20 degrees at each front leg.
5. The basket behind the lidar, its middle 65 mm behind the middle of the body.
6. The camera mount under the front edge, between the two front arms: four M3 in the holes 64 and 76 mm in front of the middle, 64 mm to each side.

## Motors and boards

Do it in this order. Steps 1 to 3 on the table, before anything is bolted on.

You need, besides the parts: a Linux PC (or the Raspberry Pi) for the firmware, a computer with [DYNAMIXEL Wizard 2.0](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/) (Windows, Linux or macOS), 3 micro USB cables for data (not only for charging), a scale, a ruler, tape for labels.

### Which leg goes where

| Leg | Place, seen from above, front = camera | Motor IDs: joint1, 2, 3, 4, gripper | OpenCR |
|---|---|---|---|
| FL | front left | 11, 12, 13, 14, 15 (as delivered) | left |
| RL | rear left | **21, 22, 23, 24, 25** | left |
| FR | front right | 11, 12, 13, 14, 15 (as delivered) | right |
| RR | rear right | **21, 22, 23, 24, 25** | right |

Two motors with the same ID on one board answer at the same time, and neither is understood. On two different boards the same ID is fine: so both boards have the same firmware, and only the two rear arms get new IDs.

### 1. Give the two rear arms their IDs

An OpenCR can do it, no U2D2 needed. It gets a helper program of ROBOTIS for that, `usb_to_dxl`, and the firmware of the chameleon afterwards.

1. On the Linux PC, OpenCR on USB and nothing else plugged into it:
   ```bash
   cd firmware/pak
   ./setup.sh                                                  # once
   ./compile.sh "$HOME/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3/libraries/OpenCR/examples/10. Etc/usb_to_dxl"
   ./upload.sh                                                 # sends what was compiled last
   ```
   No answer from the board: hold its button SW2, press RESET, let go of both, and `./upload.sh` again. The same program is in the Arduino IDE under File → Examples → OpenCR → 10. Etc → usb_to_dxl.
2. Power off. Plug in **one** arm, the one that will be RL, into one of the three 3-pin DYNAMIXEL sockets of the OpenCR. Battery on, switch on: USB alone does not feed the motors.
3. DYNAMIXEL Wizard → Options: protocol 2.0, the port of the OpenCR, 1 Mbps (1000000), IDs 0 to 30 → Scan. It finds 11, 12, 13, 14, 15. It finds nothing: the arm may have another speed; scan at all speeds. A motor fresh from the box has ID 1 and 57600.
4. For each of the five: torque **off** → in the table select `ID` → choose the new one → Save. 11 → 21, 12 → 22, 13 → 23, 14 → 24, 15 → 25. A motor that was not at 1 Mbps: also `Baud Rate (Bus)` → 1 Mbps.
5. Scan again: 21 to 25 and nothing else. Put a label on the arm: RL.
6. Power off, the other arm, the same again, label RR.
7. Scan the other two arms as well, one after the other: each must show 11 to 15. Labels FL and FR.

Other numbers than these: change `ARM_IDS` in [firmware/pak/chameleon_opencr/arm_config.h](firmware/pak/chameleon_opencr/arm_config.h): first joint1, 2, 3, 4, gripper of the front leg, then of the rear one. Both boards get the same file, so the front arms must be alike and the rear arms too.

### 2. Firmware on both boards

On the Linux PC or the Raspberry Pi, one board after the other:

```bash
cd firmware/pak
./setup_compile_upload.sh          # the first board
./upload.sh                        # the second board: the same file, nothing to compile again
```

Hold the board still when it starts: it measures its gyro for 2 s and then beeps once. Put a label on each: LEFT, RIGHT.

### 3. Each board with its two arms, on the table

Power off → both arms into their own DYNAMIXEL socket (any of the three) → battery on. Look at what the board says: `cat /dev/ttyACM0`

| Line | Means |
|---|---|
| `M,…` many times a second | the ten motors: place, speed, current each, then ten temperatures |
| `D,11:1020,…,23:x,…` every 5 s | a motor is missing: `x` = no answer. Its ID or its cable |
| `F,0,0,0,0,0,0,0,0,0,0` | no errors. Not 0: 1 voltage, 4 too hot, 32 overload; -1 no answer |
| `S,…,11.9` | the last number is the voltage of the battery |

No `D` line any more and no `nan` in `M`: all ten are there. From now on the arms hold themselves stiff: do not force them, switch the board off first.

### 4. Cables

Only plug in or out while both boards are switched **off**.

| From | To | |
|---|---|---|
| Arm FL, arm RL | DYNAMIXEL sockets (3 pins, TTL) of the LEFT board | each arm its own socket |
| Arm FR, arm RR | DYNAMIXEL sockets (3 pins, TTL) of the RIGHT board | each arm its own socket |
| Battery 1 | LEFT board | |
| Battery 2 | RIGHT board | never one battery for both |
| LEFT board, micro USB | Raspberry Pi, always the same USB socket | the socket is how it is told from the other |
| RIGHT board, micro USB | Raspberry Pi, always the same USB socket | |
| Lidar LDS-03, by its USB adapter | Raspberry Pi | |
| RealSense D435 | Raspberry Pi, a USB 3 socket (blue) | |
| 5 V of the Raspberry Pi | a supply of its own, **not** an OpenCR as in the TurtleBot | see below |

**Never connect 12 V to 12 V or 5 V to 5 V of the two boards.** They are two supplies, and one would push current into the other. Their grounds meet through the USB cables, that is fine. Each OpenCR has an IMU: `srf-imu` makes one out of the two for the localization (`imu/data`). The walk takes turning and tilt from there too. Leave enough cable at each arm for joint1 to turn to both sides.

How long the cable from each arm to its board has to be. Calculated from the drawings, from the socket up through the plate to the motor in the foot of the arm, **not measured on a real one**:

| Arm | At least |
|---|---|
| FL | 100 mm |
| RL | 160 mm |
| FR | 165 mm |
| RR | **195 mm** |

Each OpenMANIPULATOR-X comes with one cable of 100 mm, two of 180 mm and two of 240 mm ([ROBOTIS](https://emanual.robotis.com/docs/en/platform/openmanipulator_x/assembly/)): four join its five motors, one goes to the board. With 240 mm for that one all four arms reach. With 180 mm RR does not. Measure it before you build. The DYNAMIXEL sockets are on the left edge of a board, so the right arms need the longer ones. The battery socket is at the front of the board and the battery behind it: each battery may need an extension cable.

### 5. How much current

The 12 V output of an OpenCR gives 4.5 A, and 12 V and 5 V together 55 W ([ROBOTIS](https://emanual.robotis.com/docs/en/parts/controller/opencr10/)). One motor alone takes up to 2.3 A when it is blocked ([XM430-W350](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/)), and a board has ten of them. So:

- It works out beforehand what a board will give. Before each step it walks the next two in its head and makes them shorter until they fit (`foresee` in `engine/nodes/walk/walk_controller_node.cpp`). Before each command to the motors it holds back what would go over the limit (`Legs::ease` in `engine/hardware/legs.cpp`).
- In the simulator the most a board gave was 4.45 A, for a moment, with the longest steps. That is close to the limit. Keep the left and right wiring, two legs on each board: it walks on two feet across from each other, so each board has one of them. All of this is calculated from torque and speed of the motors, **not measured on a real one**: an OpenCR does not measure it. The tab **Legs** shows it for each board.
- Give the Raspberry Pi a supply of its own. With the lidar and the camera it takes about 10 W (estimated), and 4.5 A at 12 V are 54 of the 55 W already. And when a battery sags, the computer goes on and the legs get their orders.
- When it is too much the voltage drops, a board starts again, or the motors say `F,…,32,…`. Then: smaller steps and slower (tab **Legs**), no shows on the floor.

### 6. Names for the two boards

Both boards look the same to Linux. They are told apart by the USB socket.

```bash
udevadm info -q property -n /dev/ttyACM0 | grep ID_PATH=      # with only the LEFT board plugged in, then with only the RIGHT one
nano ../udev/99-chameleon.rules                               # put the two values in place of LEFT_ID_PATH and RIGHT_ID_PATH
sudo cp ../udev/99-chameleon.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/opencr_left /dev/opencr_right                      # both are there
```

### 7. The first time

1. **Hang it up so that the feet are free.** Keep a hand on the switches.
2. On the Raspberry Pi `./run-real.sh`, on the PC `./run-viz-web.sh` with the address of the Raspberry Pi (`SERVER=<address>:9000`). Nothing moves before "Stand up".
3. E-STOP that lets go of the torque (in the menu of the targets). Now turn each joint **by hand** and look at the 3D view:

   | You move | On the screen | If not |
   |---|---|---|
   | a leg | the same leg moves | front ↔ rear: the IDs (step 1). Left ↔ right: the names (step 6) |
   | joint1, 2, 3, 4 one by one | the same joint, to the same side | other side: put `-1` at its place in `ARM_DIR` of `arm_config.h` and upload to **both** boards |
   | the gripper open and closed | the same | |
   | an arm into the shape of a Γ: the upper arm straight up, the rest straight out, away from the body | joint1 to 4 near 0 (topic `joint_states`) | the motor sits turned on its horn: do not go on |

4. Put the legs about as they are when it stands, reset the E-STOP, press "Stand up", still hanging. Watch that no leg touches another.
5. Then on the floor: Stand up → Sit down → one foot at a time, 30 % speed → two feet. Shows last.
6. E-STOP without torque **drops it**: hold it, or use the one that holds.
7. Measure, and write it into the URDF: the weight, and the height of the lidar beam above the plate (27 to 34 mm).

## What has been checked

Checked in the simulator, against where the body and the things really are (`./build/chameleon_tests`):

- one foot at a time: 20 s of walking forwards, backwards and sideways gives about 95 cm, turning about 170 degrees. The plate tilts by 2 degrees at most, motor current 0.35 A on average, 1.5 A at most
- it believes it has walked 85 to 87 of 95 cm: the feet slip. The lidar and the map make up for it; near a thing, without the map, the camera does
- between two walls 64 cm apart, a person only holding forward with 26 cm steps: 33 cm wide with 9 cm steps in there, no wall touched, and long steps again behind it
- a goal behind a box: reached to within 10 cm, the box not touched
- the track, 3.9 x 3.2 m, 64 cm at its narrowest: it makes the map by itself in 80 to 120 s, with the lidar as blind behind as the real one
- the mission on that track: from the start to the far end, take the can, put it on the back, bring it to the start. 171 to 208 s in eight runs, the walls not touched
- every pose and show, to within 2 degrees and 1 cm (tilted, the plate is 0.7 cm higher than it says)
- picking up and stowing a soft can and a carton at four places, and that they are still in the basket after walking and turning
- no leg touches another one, the plates, the lidar or the basket

Known: when the computer is overloaded (three simulators at once) it goes on between two walls with 3 to 5 cm/s instead of 15. Why is not found yet; on a Raspberry Pi it has not been tried.

The firmware runs in a test on the PC with imitated motors, connected to the real driver.

Not checked: the steps under "Motors and boards" follow the documents of ROBOTIS and our firmware, nobody has gone through them yet with the real parts; the firmware has not been compiled for the board, the bolts have not been tried on real plates, the mass and the friction of the grippers on the floor are estimates, and how long the motors and batteries last is not known. The fingers in the simulator are heavier to move than real ones (`armature`): without that they go into the thing and throw it.

## What is where

`engine/walk/` the steps · `engine/hardware/` the boards · `engine/devices/` what the control loop reads and writes · `configs/simulator/robots/` URDF and meshes · `configs/simulator/robots/chameleon.yaml` motors and sensors of the simulator · `firmware/` the OpenCR · `simulator/` `real/` `viz/web/` the three programs.
