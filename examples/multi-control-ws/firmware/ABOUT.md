English · [한국어](ABOUT_KO.md)

# firmware (this workspace's own, one set per robot)

A **deliberate copy** of `libs/opencr-srf/firmware`. The robots are built differently, so each has a folder with its robot name (`$HOSTNAME`):

- `pak/` — as the original (wheel ID 1 = right, 2 = left)
- `pa23/` — a robot whose motors 1 and 2 are swapped and whose left wheel turns backwards (`WHEEL_LEFT_ID` · `WHEEL_RIGHT_ID` · `WHEEL_LEFT_SIGN` in `turtlebot_opencr.ino`)
- `sikpi/` · `turtle11/` — robots whose motors 1 and 2 are swapped and whose two wheels both turn backwards (`WHEEL_RIGHT_SIGN` on top of the above)

`../deploy-pi.sh` sends each robot only its own folder, to `~/multi-control-ws/firmware/` on that robot (`pak/` when no folder has its name). Compiling and uploading happen on the robot (`./compile.sh` → `./upload.sh`, see README.md).
For a new robot, copy `pak/` to `<name>/` and edit it.
