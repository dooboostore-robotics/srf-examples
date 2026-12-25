English · [한국어](README_KO.md)

# smoke

After changing a library, this starts each app in simulation without a window and has it do the smallest real job. One line per app (passed · failed · seconds · reason) comes out, and it ends with 1 if any of them failed.

## Flow

```mermaid
flowchart LR
    R["run-smoke.sh"] --> B["build the app"]
    B --> A["start the app<br/>no window"]
    A --> C["smoke_client<br/>one job"]
    C --> K["stop it,<br/>check exit code"]
    K --> O["one line<br/>passed · failed"]
```

## Running

```bash
tests/smoke/run-smoke.sh                             # all of them
tests/smoke/run-smoke.sh recycling-ws rgbd-slam      # only the chosen ones
```

| Name | The job |
|---|---|
| `recycling-ws` | Drive 0.7 m ahead on a saved map. Does not write to the original folder (a copy) |
| `multi-control-ws` | The robot connects to a stand-in for the viz server; drive · save the map |
| `physical-ai-ws` | Starts the stand-in for the real robot and the copy: does the matched copy stay closer |
| `rl_recycling-lidar` · `rl_recycling-lidar+camera` | Starts a mission: does it get 0.5 m away. Uses the GPU and the original's YOLO |
| `rgbd-slam` | Replays a recording and saves the map |
| `default-ws` | An app not in use now, so it runs only when named |

| Environment variable | Default | |
|---|---|---|
| `BUILD` | `tests/build/smoke` | Build folder |
| `JOBS` | `nproc` | |
| `NO_BUILD=1` | | Use what is already built |
| `CMAKE_ARGS` · `LIBREALSENSE_ROOT` | | Passed on to cmake · for building `rgbd_slam_real` |
| `PORT` | 9500 | Uses three ports from here. Fails when something else is using them |
| `OUT` | a temporary folder | Logs · maps. The temporary folder is deleted when everything passed |
| `BAG` | | The recording `rgbd-slam` replays. Recordings are not in git |

## Measured

Simulation on a laptop, 2026-12-24, once. This test only checks **whether the apps run**: it does not measure accuracy.

| Name | Result |
|---|---|
| `recycling-ws` | Drove 0.72 m, 0.15 m from the goal |
| `multi-control-ws` | Drove 0.61 m, 0.20 m from the goal, 838 wall cells in the map |
| `physical-ai-ws` | Wheel difference 47.10° → 0.10° (when given the real one's exact values) |
| `rl_recycling-lidar` · `+camera` | Got 0.51 · 0.50 m away |
| `rgbd-slam` | 674 frames used, 323 wall cells in the map |

Earlier runs on the same day also had failures: both `rl_recycling` ones because the ground truth did not arrive, and `recycling-ws` because it said there was no path.

## smoke_client

A program that connects to a running app and has it do one job. 0 means it worked.

```bash
smoke_client drive --x X --y Y                 # to that place with navigate_to_pose (more than 0.3 m away)
smoke_client plan                              # arm planning only: 2 cm above where the fingertips are now
smoke_client save --name N                     # checks that the map has walls, then saves it
smoke_client moved --topic T --distance M      # did the robot of that topic get M away
```

It connects with `--server HOST:PORT`, or waits for a robot to connect with `--listen PORT`. `--seconds N` is the limit for waiting.
