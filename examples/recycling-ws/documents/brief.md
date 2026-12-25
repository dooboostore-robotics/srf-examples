English · [한국어](brief_KO.md)

# What this project makes

One mobile robot with an arm sorts recyclables by itself. It drives around a small closed arena, finds a can, a PET bottle and a paper item on the floor, and puts each one in its own bin.

This page is the short introduction. The exact behavior is in the [mission spec](mission.md).

## The robot and the arena

- The robot: a TurtleBot3 Waffle Pi with an OpenMANIPULATOR-X arm and a RealSense D435 camera on the wrist.
- The arena: a closed maze with three bins (can · PET · paper). The robot knows the bins from its map and finds the items itself.
- The start: a person gives one sentence, `분리수거해` ("sort the recycling").

## Five steps

1. **Find**: it stops at a search spot, turns once and looks. The detector names the type of each item.
2. **Measure**: the depth image turns "it is in the picture" into a position in front of the robot.
3. **Drive**: Nav2 takes it to the item, and later to the bin, around obstacles.
4. **Pick**: the arm grasps the item with a scripted motion. A learned model (VLA) can be switched on instead.
5. **Place and check**: it drops the item in the bin, checks that it went in, and looks for the next type.

Every step starts from the result of the step before it, in one run without a person in between.

## Rules we keep

- **Not sure, not touched.** An object without a known type is left alone.
- **Measured, not assumed.** Holding is judged by the gripper current, placing by where the fingertip was over the bin.
- **Limited retries.** After a few failures the robot skips that item and goes on.
- **The result says what is missing.** A finished mission lists both the placed and the missing types.
- **The model does not have the last word.** The code limits joints and speeds before anything moves ([safety](software-architecture/06-safety-and-testing.md)).
- **The simulator is not the real robot.** A success in the simulator does not count as a success on the real one.
