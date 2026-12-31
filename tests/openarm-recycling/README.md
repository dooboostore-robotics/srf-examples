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
| `ml/` | training of the detector |

Items come in at one end of the 4 m belt. Robot 1 stands on one side, robot 2 is 1.9 m further on the other side, each with its four bins beside and behind it; seen from above, those of robot 2 are turned by half a turn. They stand opposite because a hand cannot take what lies right at the rail of its own side: what robot 1 cannot reach there is on the far side of robot 2. `--layout one_side` puts both on one side. An item that would lie wider than the 34 cm between the rails is turned along the belt, and a bag or a sheet is kept off the rails: the scanned bags are stiff, and one wedged between the rails stopped the belt for a whole run. What is too wide in every way is not fed, and the report names it.

The robots stand 0.30 m from the middle of a belt 34 cm wide. That place was searched: robot height, distance, belt height and width, with the cameras left as the robot has them. Against the place before (0.39 m, belt 40 cm) it brought more cans and bottles to the right bin (31.6 % instead of 24.3 %), but in those runs the belt of the simulator could be slowed down by an item rubbing at its side, so take the direction and not the numbers. The score now: 34 % of the items that have a bin (34.6 % = 935 of 2706 in seeds 41-64 run twice, 32.5 % = 287 of 882 in seeds 65-80 that nothing was tuned on; 240 s each at 0.10 m/s, all eight kinds, both kind and position from the simulator). Two equal runs differ by about 2 points. About a third of the items is wider than the hand opens, and it takes almost no film. The fingers press an item at most 0.44 mm (can) to 0.75 mm (box) deep: `grip_stiffness` in `configs/line.yaml`, chosen from that depth and not from the score. It has a price: the front of the stand overlaps the diagonal brace of the belt, so on a real line one of them has to change; and the arms start with the hands above the belt, because no way was found there from arms that hang down.

Which kind goes into which bin, and with which arm, is said once, in `bins` of `configs/line.yaml`. One bin can take several kinds; a kind without an arm is left to the end of the belt. An arm without work stands above the middle of its own zone, or in the pose `ready` of `configs/line.yaml` gives it: by default the robots stand turned by 20° towards the incoming items (`turn`) and both hands, with their cameras, look that way too. **Behind a robot is no place for people while it works: its arms swing there to reach the bins.**

`--pick` lets the robots work: each arm takes the kinds of its own bins. Glass, styrofoam and other have no bin at the robots and are left. The simulator tells them where the items are and what they are; with `--detector URL` the class comes from the detector instead (below). An arm looks for a place where it meets the item, follows it with the belt, closes, lifts, and lets go over its bin; every motion is a goal for the same controllers as in examples/openarm. `--film VIEW` writes pictures of one view while it runs. On its way in the hand keeps clear of the item and its neighbours, and goes over them where the straight way would touch. The motors hold the arm like springs, so its weight pulls the hand down: every path is commanded that much higher (weight on the joint ÷ gain of the motor), and what is left is measured and added. When a path is cut off on its way (the E-STOP, or the arms stopped by themselves), that arm ends its work and says why. The paths of one arm join without a stop: each carries the time it begins at, the planner looks from there, and the arm measures itself how late it follows (`FollowLag`, about 0.05 s). The hand goes at most 58 mm over an item, because the camera mount is there; it lets go only once both fingers have opened away from the item, and sooner than the end of the way when hand and speed are already well inside the bin. An open hand measures 82.6 mm between the finger tips, and above 80 mm some items stay hanging on them, so 78 mm is the widest it takes. A hand that leans keeps both fingers at one height when it leans along the item: that alone brought 140 of 334 against 126 of 336 (the same six seeds). All of the above together brought 39.4 % (132 of 335) of the items that have a bin against 35.5 % (117 of 330) of the program before, 2.75 instead of 2.44 a robot a minute, with 3 empty hands in 157 tries instead of 18 in 156 and nothing in a wrong bin (seeds 201-206 side by side, 240 s each, kind and position from the simulator). Since then a path is sent 0.15 s before it begins (a later one is refused and the arm stands for a second), a slanted grip counts only the width the fingers cover, and an item of 75 mm or more is let go only standing over the bin: 40.4 % (272 of 674) against 37.6 % (251 of 667) on the same twelve seeds (201-212), 2.84 instead of 2.61 a robot a minute, and no refused path. Six of those seeds alone gave +3.8 points, the other six +1.8, which is within what two equal runs differ. In the last six, items in a wrong bin: 3 before, 1 after. This part is not finished: most items still pass.

With `wrist: true` the hand on its way down also looks with the depth of its own wrist camera and corrects where it closes; `wrist_noise` gives that depth holes at edges, missing points on shiny places and jitter (guessed values, not yet measured on a real D405), and `place_error` tells the arms every place wrong by that much, to test it. Clear plastic has no depth and keeps the told place. It is on by default; with true places there is nothing to correct.

At the end it prints for every kind how many went into the right bin, into a wrong one or past the robots, and where they ended, items that stood still or lay against another one, the smallest distance between the two arms of a robot and whether they touched, items an open hand touched before it closed and those that fell over because of it, and what each arm did.

`picking` in `configs/line.yaml` says how much an arm dares; the collision checks, limits and automatic stops are the same in all three. `careful` keeps each arm on its own half. `bold` (the default) lets both arms into the middle in front of the robot: each writes down when its path is where, and an arm leaves only on a path that does not meet the one of the other. It holds on to a way it found (and checks it again with the present scene before it leaves), and also goes for items up to 78 mm wide and for faster rolling ones. `eager` also leaves at once and, with no sure grasp left, tries flat items, high spots of film and what it missed. In 32 untouched seeds (201-232, 240 s each, 12 side by side, kind and position from the simulator) they brought 28.8 %, 31.5 % and 28.2 % of the items that have a bin: bold +2.6 points over careful (95 % range +1.1 to +4.3), eager no better than careful with 1.7 times as many tries. That was measured before the changes above, with items up to 86 mm and the middle lent to one arm at a time. The arms of bold and eager come closer to each other, 75 and 78 mm instead of 144 mm at the nearest; no contact and no automatic stop in any.

With `--detector http://127.0.0.1:8771/detect/belt_v5` the cameras of each robot that `detector.cameras` names (chest and both wrists) are drawn 5 times a second and sent to a running [object-detector-server](../../examples/rl_recycling/object-detector-server). An arm then knows only the items its camera has seen, and takes the class the server says (`detector:` in `configs/line.yaml`: an answer counts from a score of 0.4, and the arm goes for the item once its class was heard with the score that `grip` gives that class: higher for a class the detector takes others for, as it sometimes calls a paper cup metal). Robot 2 is also told what robot 1 saw and left alone: that item moves on with the speed it had, until it comes to where the own camera of robot 2 looks. With `belt_v7` the turned robots, the looking hands and these scores together brought 33.3 % (226 of 678) of the items that have a bin against 25.1 % (167 of 665) of straight robots with the chest camera alone, 2.36 instead of 1.74 a robot a minute, with 7 in a wrong bin in 225 and in 208 tries (seeds 201-212, 240 s each; the scores were chosen on the first six, the last six alone gave 31.8 % against 24.0 %). With the kinds from the simulator turning brought nothing. **Place, size and pose still come from the simulator**: this measures what the camera view and the class cost, not errors in position.

Each robot is its own App and runs the nodes of [examples/openarm](../../examples/openarm) (controllers, limits, collision check, E-STOP), compiled from there.

## Unfinished

- A hand that something holds back more than 4 cm behind its way opens and goes straight up instead of pushing on. It is not proven yet: test_caught_hand passes on some runs and fails on others (the hand is pushed 0.16 to 0.31 rad off, the limit is 0.23; before the change it was 0.93 to 0.96). No belt runs with it.
- Arms that sagged before the start do not begin: they find no way over a bin. test_start_pose shows it and is expected to fail.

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
