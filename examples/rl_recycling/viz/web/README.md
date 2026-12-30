English · [한국어](README_KO.md)

# rl_recycling web viz

Watch and command a running rl_recycling app from one browser. It comes from `examples/recycling-ws/viz/web`, without the VLA page and the button for clearing boxes.

```bash
./run-viz-web.sh          # builds and connects to the app at 127.0.0.1:9700 → http://localhost:8080/
SERVER=127.0.0.1:9750 WEB_PORT=8095 ./run-viz-web.sh
./stop-viz-web.sh
```

It opens on this PC only. To see it from another device, give `--bind 0.0.0.0` (enter the PIN shown in the terminal). If the robot accepts only the Apps in its list, give `--secret-key-file FILE --server-public-key KEY`.

Start the app with `--relay`. The object-detector is also a program that connects to the app, so unless the app passes its messages on, the detection server panel says "소식 없음" (no news).

## Pages in this folder

| Page | File | What it shows | Where it comes from |
|---|---|---|---|
| Learned policy (RL) panel | `Policy.ts` | Whether the policy or the base controller (RPP) is driving, the name of the driving model, how often it handed over and why, picking state, two on/off buttons | `rl_controller_server: …` · `rl_pick: …` in `diagnostics`, the parameter `FollowPath.policy_folder` |
| Detection server panel | `Detection.ts` | Whether the detection app is connected, whether the server is alive, the model in use, detection speed | `object_detector/status` (every 3 s) |
| Recycling panel | `Recycle.ts` | Start · stop, the current step, whether it is blocked and waiting | `recycle/status` |
| Mission panel · mission-marker tab | `Skills.ts` · `MissionMap.ts` | Skill state · running skills, placing bins · cells · search points | `skills/status` · map markers |

The panels are TypeScript (SWC) in `front/`: `index.ts` puts them on the page, and `build.mjs` bundles them into `artifacts/viz/web/rl_recycling.js`, the one file the viewer loads. Change the `.ts`, never the `.js`; the build of the viewer runs `build.mjs` when a source changed.

The other panels (map · SLAM · Navigation · MoveIt · Manipulator · Teleop · Diagnostics · drivers …) come from the `viz/` of each library.

- Switching on and off changes `FollowPath.enable` of `rl_controller_server` and `enable` of `rl_pick`. Restarting the app brings back the values of the settings file.
- The button text follows the state the robot reports, not what was pressed.
- In the handover counts, "틱" (ticks) is the number of control cycles the base controller drove instead, and "번" (times) is how often the policy handed over.
- Layers switched off in the mission-marker tab stay in `mission_layers` in the address.
