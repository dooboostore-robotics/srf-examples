# openarm-recycling

[한국어](README_KO.md)

A belt for sorting waste with two OpenArms that stand on opposite sides of it. Each robot has four bins around it. Its left arm fills the two on its left, metal (yellow) and paper with cartons (brown), its right arm the two on its right, plastic (blue) and film (green). What the first robot misses is left for the second, and the rest falls into the grey bin at the end of the belt.

Now: the simulator of the belt with both robots, items that come at random, a count of what ends where, and a first version of the picking. Simulation only.

| Folder | What |
|---|---|
| `simulator/` | the belt line: world, two robots, items, counting, pictures. The part without robots' controllers (`belt_world`) is also what `data-make` draws with |
| `engine/planning/` | one arm in the world: IK, collision with belt and bins, where it reaches |
| `engine/picking/` | the picking of one arm: which item, the way there and to the bin, sending it to the controller, stopping |
| `configs/` | `line.yaml` (belt, bins, views, cameras), `items.yaml` (the items), `worlds/line.yaml` (belt, stands, bins, robots), `objects/` (open bins, items) |
| `data-make/` | training pictures of the belt |
| `engine/policy/` | the learned pick (`--policy`): what it sees, its steps to the controller |
| `ml/` | training of the detector, and of the learned pick ([rl_pick](ml/rl_pick/README.md)) |

Items come in at one end of the 4 m belt. Robot 1 stands on one side, robot 2 is 1.9 m further on the other side, each with its four bins beside and behind it; seen from above, those of robot 2 are turned by half a turn. They stand opposite because a hand cannot take what lies right at the rail of its own side: what robot 1 cannot reach there is on the far side of robot 2. `--layout one_side` puts both on one side.

The robots stand 0.30 m from the middle of a belt 34 cm wide. That place was searched: robot height, distance, belt height and width, with the cameras left as the robot has them. Against the place before (0.39 m, belt 40 cm) it brought more cans and bottles to the right bin (31.6 % instead of 24.3 %), but in those runs the belt of the simulator could be slowed down by an item rubbing at its side, so take the direction and not the numbers. The score now: 34 % of the items that have a bin (34.6 % = 935 of 2706 in seeds 41-64 run twice, 32.5 % = 287 of 882 in seeds 65-80 that nothing was tuned on; 240 s each at 0.10 m/s, all eight kinds, both kind and position from the simulator). Two equal runs differ by about 2 points. About a third of the items is wider than the hand opens, and it takes almost no film. The fingers press an item at most 0.44 mm (can) to 0.75 mm (box) deep: `grip_stiffness` in `configs/line.yaml`, chosen from that depth and not from the score. It has a price: the front of the stand overlaps the diagonal brace of the belt, so on a real line one of them has to change; and the arms start with the hands above the belt, because no way was found there from arms that hang down.

Which kind goes into which bin, and with which arm, is said once, in `bins` of `configs/line.yaml`. One bin can take several kinds; a kind without an arm is left to the end of the belt. **Behind a robot is no place for people while it works: its arms swing there to reach the bins.**

`--pick` lets the robots work: each arm takes the kinds of its own bins. Glass, styrofoam and other have no bin at the robots and are left. The simulator tells them where the items are and what they are; with `--detector URL` the class comes from the detector instead (below). An arm looks for a place where it meets the item, follows it with the belt, closes, lifts, and lets go over its bin; every motion is a goal for the same controllers as in examples/openarm. `--film VIEW` writes pictures of one view while it runs. On its way in the hand keeps clear of the item and its neighbours, and goes over them where the straight way would touch. The motors hold the arm like springs, so its weight pulls the hand down: every path is commanded that much higher (weight on the joint ÷ gain of the motor), and what is left is measured and added. When a path is cut off on its way (the E-STOP, or the arms stopped by themselves), that arm ends its work and says why. This part is not finished: most items still pass.

At the end it prints for every kind how many went into the right bin, into a wrong one or past the robots, and where they ended, items that stood still or lay against another one, the smallest distance between the two arms of a robot and whether they touched, items an open hand touched before it closed and those that fell over because of it, and what each arm did.

`picking` in `configs/line.yaml` says how much an arm dares; the collision checks, limits and automatic stops are the same in all three. `careful` keeps each arm on its own half. `bold` (the default) lends the middle in front of the robot to one arm at a time, holds on to a way it found (and checks it again with the present scene before it leaves), and also goes for items up to 86 mm wide and for faster rolling ones. `eager` also leaves at once and, with no sure grasp left, tries flat items, high spots of film and what it missed. In 32 untouched seeds (201-232, 240 s each, 12 side by side, kind and position from the simulator) they brought 28.8 %, 31.5 % and 28.2 % of the items that have a bin: bold +2.6 points over careful (95 % range +1.1 to +4.3), eager no better than careful with 1.7 times as many tries. The arms of bold and eager come closer to each other, 75 and 78 mm instead of 144 mm at the nearest; no contact and no automatic stop in any.

With `--detector http://127.0.0.1:8771/detect/belt_v5` the chest camera of each robot is drawn 5 times a second and sent to a running [object-detector-server](../../examples/rl_recycling/object-detector-server). An arm then knows only the items its camera has seen, and takes the class the server says (`detector:` in `configs/line.yaml`: an answer counts from a score of 0.4, and the arm goes for the item once its class was heard with 0.55). Robot 2 is also told what robot 1 saw and left alone: that item moves on with the speed it had, until it comes to where the own camera of robot 2 looks. **Place, size and pose still come from the simulator**: this measures what the camera view and the class cost, not errors in position.

With `--policy policy.onnx` a learned policy reaches, closes and lifts in place of the rules; what to pick and the way to the bin stay with the rules, and without it the rules do everything. It sees the truth of the simulator, so it is for the simulator only. [ml/rl_pick](ml/rl_pick/README.md) has how it is learned and what is not solved yet. `--record FILE` writes the arms and the items of every step to `FILE.bin` and `FILE.json`.

Each robot is its own App and runs the nodes of [examples/openarm](../../examples/openarm) (controllers, limits, collision check, E-STOP), compiled from there.

## Build and run

The arm model v1.0 is not in this repository. `make-config.sh` takes its URDF and packages from where you have them and writes `artifacts/` (not in git): the packages, and a copy of the URDF.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./make-config.sh --urdf arm.urdf --package openarm_description=DIR --package openarm_bimanual_moveit_config=DIR --package realsense2_description=DIR

# in real time until Ctrl-C, robots at ports 9000 and 9001. Only this computer reaches them: --bind 0.0.0.0 opens them to the network without security, so anyone there can move the arms
./build/simulator --config artifacts/app.yaml --world configs/worlds/line.yaml

# 300 s as fast as it goes, then the count and pictures: the views of `line.yaml` and the three cameras of each robot. No screen needed
./build/simulator --config artifacts/app.yaml --world configs/worlds/line.yaml --seed 1 --seconds 300 --pictures out

# where the hands reach on the belt, in numbers and drawn on it. --layout one_side: both robots on one side
./build/reach --config artifacts/app.yaml --world configs/worlds/line.yaml --pictures out

ctest --test-dir build  # e_stop runs the whole line for two minutes, and only where artifacts/app.yaml exists
```

An arm that was stopped (E-STOP, or by itself) ends its picking, also when the E-STOP was pressed while it stood still. Releasing the E-STOP does not start it again: start the simulator again for that.

Each robot has a chest camera and one on each wrist (`cameras` in `configs/line.yaml`: link, lens, tilt). All three look exactly where the URDF points them.

The items are the ones the detector learns from (`configs/items.yaml`). `ItemShop` picks the class and who makes the item: `FileItems` (an object file, stretched and repainted) or a shape made up from numbers in `simulator/items/shapes` (can, bottle, pack, dish, tube, crumpled ball, sheet, bracket, glove). There are eight classes: metal, paper, carton, plastic, film, glass, styrofoam, other. `Crusher` steps on it, squeezes it, folds it, and `PrintMaker` draws a new print for every item. The same seed gives the same items. Finished items stay counted, but only the newest 8 stay in the world (`feed.keep`): a pile in a bin makes the physics slower with each item.
