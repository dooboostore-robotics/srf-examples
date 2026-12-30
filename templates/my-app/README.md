English · [한국어](README_KO.md)

# my-app: start your own app here

A TurtleBot3 Waffle Pi (OpenCR wheels and IMU, LDS-03 lidar) that drives, makes a map and runs a node of your own. The same engine runs on the robot and in the simulator, only the devices differ.

## Run it

```bash
./run-simulator.sh     # the app in the simulator: a window, W A S D drives
./run-viz-web.sh       # in a second terminal, then open http://localhost:8080/
./build/srf/srf topic echo nearest_obstacle   # in a third one: what your node says
```

On the robot: `./run-real.sh` (`--opencr PORT`, `--lidar PORT` when they are not found). Checked in the simulator only.

## What is where

```text
my-app/
  CMakeLists.txt  build.sh  run-real.sh  run-simulator.sh  run-viz-web.sh
  configs/     app.yaml · robots/ (one file per robot) · worlds/
  engine/      app.hpp · engine.hpp · engine.cpp (which nodes run, with which settings) · nodes/ (one folder per node of yours) · description/ (URDF + meshes)
  real/        main.cpp: on the robot, real devices
  simulator/   main.cpp: on the PC, simulated devices · world/
  viz/web/     main.cpp: the web viewer
  firmware/    the OpenCR board's program
  artifacts/   maps and files the app makes (not in git)
```

Every app in this repository is laid out like this. Robot settings, worlds, the description and the firmware are **this app's own copies**: change them freely, no other app notices.

## Make it yours

1. Copy the folder and add the libraries. Inside srf-examples skip this step: `../../libs` is used when there is no `libs/`.

```bash
cp -R srf-examples/templates/my-app my-app && cd my-app && git init
for lib in srf-engine srf srf-mux srf-control srf-tf srf-map srf-localization srf-point-cloud-reconstruction srf-cartographer srf-nav srf-viz srf-teleop opencr-srf lds03-srf srf-simulator; do
  git submodule add https://github.com/dooboostore-robotics/$lib.git libs/$lib
done
```

2. Give it your name:

```bash
name=sweeper   # letters, digits and _
grep -rlI my_app . --exclude-dir=libs --exclude-dir=build --exclude-dir=.git | while read -r file; do sed -i.bak "s/my_app/$name/g" "$file" && rm "$file.bak"; done
mv engine/description/my_app_description "engine/description/${name}_description"
```

3. Your node: copy `engine/nodes/nearest/`, add the `.cpp` to `my_app_engine` in `CMakeLists.txt` and one `add(...)` line to `engine/engine.cpp`.
4. Another library: one more name in the `foreach(lib ...)` of `CMakeLists.txt`, its target in `target_link_libraries`, its nodes in `engine/engine.cpp`. Navigation, for example: `add_navigation` in [examples/twin/engine/engine.cpp](../../examples/twin/engine/engine.cpp). Its panel is added in `viz/web/main.cpp`.
5. Another robot: `engine/description/`, `configs/robots/` and the device in `real/main.cpp` and `simulator/main.cpp`.
