English · [한국어](README_KO.md)

# chameleon: four arms that walk

Four ROBOTIS OpenMANIPULATOR-X as legs on the plates of a TurtleBot3 Waffle Pi. Nothing is drilled or cut: stock parts, put together in another way, plus one printed camera mount and a basket folded from paper. The closed grippers are the feet. A chameleon walks like this: four legs, and each foot is a pair of tongs.

It stands, walks in every direction, turns, sits down, takes poses, makes a map, drives to a goal, and picks a thing up with a front leg and puts it on its back. **So far only in the simulator: no real one has been built.**

## Run it

```bash
./run-simulator.sh     # a window: the chameleon stands up
WORLD=configs/worlds/arena.yaml ./run-simulator.sh   # or on a track with narrow passages, a can at its far end
./run-viz-web.sh       # in a second terminal, then open http://localhost:8080/
./build.sh tests && ./build/chameleon_tests
```

In the web viewer: W A S D walks, U O walks sideways while it looks ahead, I K raises and lowers the body while it stands (the keys of the drone teleop), E-STOP is in the menu of the targets, a goal is set on the map. **SLAM** → Make the map by itself: it goes to the places it has not seen yet until the map is complete; save and load it in the tab **Map**.

The tab **Legs**:

| | |
|---|---|
| Stand up, Sit down | |
| Feet at a time | **2, crosswise** (the default): up to 17 cm/s. It takes 1.5 s to get that fast and 0.5 s to stop. **1**: three feet always stand, 4.5 cm/s. Commands below 4 cm/s, as when it goes up to a thing, are walked one foot at a time in both: so slow, two feet step on the spot and slide |
| Stance | **Wide**: the feet out to the corners. **Narrow**: ahead of and behind the body, like a horse, 42 cm wide and not 57. **Automatic** (the default): narrow while something is beside it |
| Step length | 2 to 10 cm, each way of walking has its own: 10 with two feet, 6 with one. Over 8 cm it is hardly faster: longer steps take longer, the motors turn no faster than 4.8 rad/s |
| Walking speed | How fast the feet move, 30 to 100 % |
| Pick up | Drive until the thing stands at most 1.5 m in front, then press it. It walks up, tilts its body until the thing is in the middle of the camera picture (low: front down, back up; high: the other way round), measures it, and takes it with the front leg on the side where the thing is while the other three carry the body. For things that stand alone on the floor, 2 to 6.5 cm wide and 5 to 15 cm high. It finds them by their shape in the depth picture: what they are, it does not know |
| Put on the back | Into the basket; then it walks on four legs again. With a thing in the hand it cannot walk |
| Poses | Stand tall, lie low, look down, look up, lean and twist to both sides |
| Shows | Wave, salute, push-ups, shake |
| Dances | Disco, waltz, rock, tango, trot: with music from the buzzers of the two OpenCR, in two parts |
| On the floor | It lies down and all four arms are free: ripple, swim, superman, bird, crab |
| | All of them end by themselves; Level or walking ends them sooner |
| Sliders | Height 6 to 20 cm, tilt up to 15 degrees, twist up to 25 |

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
3. Between the layers: the front OpenCR (drives FL and FR) with its battery and the Raspberry Pi, and, turned around, the rear OpenCR (RL and RR) with its battery. One OpenCR cannot feed four arms: its 12 V output gives 4.5 A. Whatever it does, a board stays under 3.5 A in the simulator, and the tests fail above that.
4. The lidar on the upper layer, its middle 50 mm in front of the middle of the body. Its beam has to be 27 to 34 mm above the plate: lower it meets the arm bases, higher the motors of joint2. Measure it. The app leaves out what the lidar meets of its own legs and basket, where TF says they are; in the web they are yellow. What the basket and the legs hide from it is a third of the way around: nearly 100 degrees behind, and 15 to 20 degrees at each front leg.
5. The basket behind the lidar, its middle 65 mm behind the middle of the body.
6. The camera mount under the front edge, between the two front arms: four M3 in the holes 64 and 76 mm in front of the middle, 64 mm to each side.

## Motors and boards

1. The second arm on each board (FR and RR) needs other motor IDs: 21 to 25 instead of 11 to 15. Once, with the DYNAMIXEL Wizard, before it shares a board with the other arm.
2. Firmware, the same on both boards, on a Linux computer or the Raspberry Pi: `cd firmware/pak && ./setup_compile_upload.sh` (see [firmware/pak/chameleon_opencr](firmware/pak/chameleon_opencr/chameleon_opencr.ino)).
3. Fixed names for the two boards: [firmware/udev/99-chameleon.rules](firmware/udev/99-chameleon.rules).
4. Both OpenCR and the lidar go by USB into the Raspberry Pi; it runs `./run-real.sh`. All four legs have to step together, so one program moves them. It gets its 5 V from **one** of the two OpenCR, as in the TurtleBot, either one: never from both, their 5 V must not be connected to each other.

First time with the real one: **hang it up so that the feet are free**, and check that each joint turns the way the viewer shows (`ARM_DIR` in `firmware/pak/chameleon_opencr/arm_config.h`). E-STOP without torque drops it.

## What has been checked

Checked in the simulator, against where the body and the things really are (`./build/chameleon_tests`):

- one foot at a time: 20 s of walking forwards, backwards and sideways gives about 95 cm, turning about 170 degrees. The plate tilts by 2 degrees at most, motor current 0.35 A on average, 1.5 A at most
- it believes it has walked 85 to 87 of 95 cm: the feet slip. The lidar and the map make up for it; near a thing, without the map, the camera does
- a goal behind a box: reached to within 10 cm, the box not touched
- the track, 3.9 x 3.2 m, 64 cm at its narrowest: it makes the map by itself in 110 to 150 s, with the lidar as blind behind as the real one
- the mission on that track: from the start to the far end, take the can, put it on the back, bring it to the start. 176 to 220 s in three runs, the walls not touched
- every pose and show, to within 2 degrees and 1 cm (tilted, the plate is 0.7 cm higher than it says)
- picking up and stowing a soft can and a carton at four places, and that they are still in the basket after walking and turning
- no leg touches another one, the plates, the lidar or the basket

The firmware runs in a test on the PC with imitated motors, connected to the real driver.

Not checked: the firmware has not been compiled for the board, the bolts have not been tried on real plates, the mass and the friction of the grippers on the floor are estimates, and how long the motors and batteries last is not known. The fingers in the simulator are heavier to move than real ones (`armature`): without that they go into the thing and throw it.

## What is where

`engine/walk/` the steps · `engine/hardware/` the boards · `engine/description/` URDF and meshes · `configs/robots/chameleon.yaml` motors and sensors of the simulator · `firmware/` the OpenCR · `simulator/` `real/` `viz/web/` the three programs.
