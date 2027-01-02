English · [한국어](simulator_KO.md)

# Simulator: moving pucks, height, D435 camera

> The Qt "truth" window (`srf default sim (truth)`) shows the real state of the simulator.
> You can move pucks here by hand and test pick/place.

The simulator entry point is [simulator/main.cpp](../simulator/main.cpp). The physics, sensors and world are in [srf-simulator](../../../libs/srf-simulator/README.md).

## 1. Run

Run these from this folder (`examples/default-ws`).

```bash
./run-simulator.sh                 # simulator window only
./run-simulator-vizweb.sh          # simulator window + web Viz (http://localhost:8080/)
./stop-simulator.sh
```

- Both scripts run `build.sh simulator` first. Arguments go through to the simulator.
- The binary is `build-mac/srf_default_ws_simulator` on macOS and `build/srf_default_ws_simulator` on Linux (`paths.sh`).

```text
srf_default_ws_simulator [--port 9000] [--duration SEC] [--world FILE.yaml] [--pucks 0-10]
                         [--seed N] [--no-noise] [--slam] [--arm] [--config APP_YAML]
```

- `--world FILE`: the world file. Default is `configs/simulator/worlds/maze.yaml`.
- `--pucks N`: keep only `puck_1` … `puck_N` from the world. Without it, the file is used as is (`maze.yaml` has `puck_1` … `puck_10`).
  `yellow_puck` stays in every case. `--pucks 0` leaves only the yellow puck.
- `--seed N`: random seed. Default 42.
- `--no-noise`: turn off sensor noise.
- `--slam`: start SLAM mapping.
- `--arm`: turn the arm on. It is already on by default, so you do not need it (`arm` defaults to `true` in `simulator/main.cpp`).

## 2. Ctrl+drag: move on the floor (x/y)

The window is `srf_simulator::SceneWindow`. Drag handling is in [scene_edit.hpp](../../../libs/srf-simulator/include/srf_simulator/scene/scene_edit.hpp) (`SceneEditor`). This app sets the move, lift and rotate callbacks (`simulator/main.cpp`).

1. Put the mouse over an object.
2. Hold **Ctrl** and drag with the left button. On macOS, Command works too.
3. The object follows the cursor on the plane at the height where you grabbed it.

```text
Ctrl + drag  →  SceneEditor calls edits.move(id, x, y)
             →  move_object() in simulator/main.cpp
             →  SimulationRunner::post(...)
             →  the simulation thread changes the object pose
```

- Only **the simulation thread** changes the world. If the UI thread changed `pose` directly, the two would race. So the change goes through the `runner().post()` queue.
- A held puck (`held`) and a fixed object (`is_static`) are not moved.

## 3. Ctrl+Shift / Ctrl+Alt: height and turn

| Keys | Action |
|---|---|
| Ctrl+Shift+drag | Change height z. Drag up to lift, down to lower |
| Ctrl+Alt+drag | Turn (yaw) |

- z is clamped to 0 – 1.0 m (`std::clamp(z, 0.0, 1.0)`).
- x and y stay the same while you lift.

Uses:

- Lift a puck into the D435 view
- Set the puck height before pick
- Imitate an object on the deck or on a shelf

## 4. "Where did the other pucks go?"

If you start with `--pucks 0`, only the yellow puck is shown. If a puck you moved is missing, check this option first.

```bash
./run-simulator-vizweb.sh                 # default (10 pucks from the file)
./run-simulator-vizweb.sh --pucks 0       # yellow puck only
```

## 5. D435 camera

- The camera is the [realsense-srf simulator](../../../libs/realsense-srf/simulator/) (`SimulatedRealSenseHardware`). It is 160×120 and runs at 5 Hz.
- Where to see it: the right-side tab of the Qt window, and the Camera tab in the web UI (`viz/web/www/plugins/camera.js`).

### When the arm is not visible

- If the arm is folded **behind or above** the camera, it is expected that you cannot see it.
- In the web Manipulator tab, move joint2 to stretch the arm forward.
- In the Camera tab, look at color and depth together. A near object (yellow) can look dark grey in color while it is bright in depth.

## 6. Pick/place test order

```text
1. Use Ctrl+drag to put the yellow puck 0.3 m in front of the robot.
2. Web AI panel: "앞에 있는 노란색 퍽을 집어 올려" (pick up the yellow puck in front)
3. pick/status: approach → descend → close → lift → done
4. "내려놔" (put it down) → place floor
5. pick again → "내 몸에 올려놔" (put it on my body) → body place
```

- For body place, the `sim/deck_free` service gives a free spot on the deck ([pick_place_node.cpp](../engine/nodes/pick_place/pick_place_node.cpp), `find_deck_free` in `simulator/main.cpp`).
- If a puck is larger than the gripper (large, 12 cm), it cannot be picked. Use the 4 cm `yellow_puck` (radius 0.02 m in `maze.yaml`).
- The simulator grasp is a kinematic attach. It is not a friction or slip model.

## 7. Troubleshooting

| Symptom | Check |
|---|---|
| Ctrl+drag does nothing | Hold Ctrl (Command on macOS) and drag with the left button. Start on the object |
| Height does not change | **Ctrl+Shift**+drag (Ctrl alone moves x/y) |
| A puck disappears | Is it `--pucks 0`? Is it held (`held`)? |
| D435 is black | Is the camera running in the Camera tab? `camera/color/image_raw` Hz |
| Arm not visible | Is the arm outside the camera FOV (behind or above)? |
