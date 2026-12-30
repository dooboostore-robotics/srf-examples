English · [한국어](ABOUT_KO.md)

# firmware (this workspace's own, one folder per robot)

A **deliberate copy** of `libs/opencr-srf/firmware`, so this workspace can change it without touching the others. Robots are built differently, so each robot gets its own folder:

- `pak/`: as the original (wheel ID 1 = right, 2 = left)

Compile and upload on the robot: `./compile.sh`, then `./upload.sh` (see `pak/README.md`).
For a robot wired differently, copy `pak/` to `<name>/` and edit `WHEEL_LEFT_ID`, `WHEEL_RIGHT_ID`, `WHEEL_LEFT_SIGN` and `WHEEL_RIGHT_SIGN` in `turtlebot_opencr/turtlebot_opencr.ino`.
