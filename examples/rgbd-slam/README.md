English · [한국어](README_KO.md)

# rgbd-slam

**Walk with a camera. Get a map.** SLAM with one depth camera in the hand: no wheels, no lidar. [See it on the site](https://dooboostore-robotics.github.io/package/srf-examples).

```mermaid
flowchart LR
  cam["camera<br/>real · sim<br/>· recording"] --> drv["RealSense<br/>Node"]
  drv -->|cloud| icp["icp_<br/>odometry"]
  drv -->|cloud| rec["3D recon-<br/>struction"]
  phone["strapped phone<br/>(setup G)"] -.->|gyro| icp
  icp -->|odom| carto["cartographer"]
  rec -->|points| carto
  carto -->|"2D map"| viz["web Viz"]
  rec -->|"3D map"| viz
```

| A phone helps | Walk once, replay often | Where it gets lost |
|---|---|---|
| With the gyro of a strapped iPhone, 18 of 21 replays of a real maze came out right. Six of the seven walks had also been used for tuning: [Measured](#measured). | A recorded walk goes through the same SLAM again, so two settings can be compared. | White walls, quick turns, people walking by: [What does not work yet](#what-does-not-work-yet). |

## What is inside

A test workspace for SLAM while walking through rooms and offices with one RealSense in the hand. No wheels, no lidar: what knows the motion is the camera (depth + colour), and the gyro of an iPhone strapped to the camera can be added (setup G).
Same layout as points-map-surface (engine · simulator · viz/web · scripts). The simulator has more bodies to compare ([bodies](#bodies---body)).

[Measured](#measured) · [What does not work yet](#what-does-not-work-yet)

## Simulator
```
./run-simulator.sh               # a person keeps walking through office (30 x 18 m) (window). --walk once | off, --no-visual, --speed-walk 0.6, --speed 2, --seed 42
./run-simulator-vizweb.sh        # + web Viz → http://localhost:8080/ (to see it on a phone too, put BIND=0.0.0.0 in front → the address and the 6-digit PIN shown in the terminal)
./tests/sim.sh                         # no window; walk_check measures the SLAM position error every second (120 s by default. Once around office takes about 313 s: SECONDS_TO_WALK=320)
./tools/record.sh                      # recordings for the replay bench (world × body, raw inputs only, no SLAM) → artifacts/bench/recordings/*.mcap
./tools/bench.sh configs/variants/*.yaml   # replays recordings × cartographer variants deterministically into a table · CSV (artifacts/bench/results/<time>/)
ICP_PARAMS="configs/icp_variants/icp_default.yaml configs/icp_variants/icp_lego.yaml" ./tools/bench.sh configs/variants/baseline.yaml   # ICP odom variants too
```

## Real device (RealSense in the hand)
```
./run-real.sh                    # camera + web Viz → http://localhost:8090/ ; press start on the page and SLAM and the recording begin 5 s later (artifacts/real/<time>-A.mcap)
./run-real.sh --phone            # + an iPhone strapped to the camera (USB, SensorStream app — libs/iphone-srf): publishes imu/data and records it. SLAM uses it only with --variant g. State in the iPhone panel of the web page
./run-real.sh --replay F.mcap    # plays a recorded walk instead of the camera through the same SLAM and page (the next frame is given only after ICP → map → loop are done: same result even on a busy PC. Ends with [replay] COUNT)
./run-real.sh --variant b        # setup B, for comparison. Without it: A (table below). Recordings are named <time>-A · -B · -G.mcap, the ready page shows [A] · [B] · [G] too
./run-real.sh --variant g --phone   # setup G: B + the gyro of the strapped iPhone. After the start, wave it: the phone's angle is found and the gyro is used from then on
BUILD=build ./run-real.sh --splats configs/gaussian_splatting_real.yaml   # + learns splats from the colour photos (off by default, GPU). Saving the map also writes splats.ply once the faces are in; after loading, the web 3D map shows them as Splats. A save writes what was learned so far (progress: gaussian_splatting in the diagnostics)
PIN=1222 ./run-real.sh           # picks a pinned build (without it: the newest). BUILD=build ./run-real.sh runs your own build
```
| Setup | File | ICP |
|---|---|---|
| A | `configs/real.yaml` → `icp_odometry_real.yaml` | 6 degrees of freedom + colour, levels itself when the floor is seen (`level_to_floor`) |
| B | `configs/real_b.yaml` → `icp_odometry_real_b.yaml` | A + the brightness of recent frames (`photometric`) + the directions of walls and floor (`level_to_planes`) |
| G | `configs/real_gyro.yaml` → `icp_odometry_real_gyro.yaml` | B + the phone's gyro (`enable_imu_fusion`). Before the angle is found, and while the phone is gone, the same as B |

- Pinned build (`artifacts/pinned/<name>`, outside git): binaries · configs · URDF · www in one folder. It keeps running as it is while the working tree changes. run-real.sh does not build.
  A fresh clone has no pinned build: `./build.sh real && ./build.sh viz-web`, then `BUILD=build ./run-real.sh` (needs librealsense2).
- What is recorded: tf · tf_static · odom (the result of that day's SLAM — `--replay` does not use it and computes it anew) · depth (16UC1, 424×240: each 2×2 reduced to one median value) · colour (848×480, plain rgb8 by default — JPEG with `--color-encoding jpeg --jpeg-quality 90`) · clouds · the phone's IMU · lens values · build commit · the full configuration. If depth, colour and lens values are there, `--replay` starts from making the clouds again (old recordings use the clouds inside them).
  The phone's own time = stamp of the IMU − `clock_offset` of diagnostics; arrival time = log time of the mcap.
- SLAM panel: what the running SLAM is made of (nodes · plugins · inputs with their Hz). Map panel: saved maps and how holes are filled on saving (3D faces · 2D map). They show "시작 전" (not started) before [start] too, and the filling you choose applies to the next SLAM runs — the app keeps it, so it stays when the browser is closed, and goes back to the config file's value when the app is closed.
- Test without devices: `rgbd_slam_real_test` (ctest, about 70 s) — with a fake D435 and a fake phone: start → end three times, camera out → in again, recording, saving the map, replay.

### Measuring the phone's angle and time offset (rgbd_slam_phone_align)
From the rotation of the camera (ICP) and of the phone alone, it solves the angle at which the phone is strapped (rpy of base_link → imu_link) and the time offset together. Any angle will do.
Strap the phone tightly, stand where walls or furniture are 1 – 4 m ahead, and turn **left-right · up-down · sideways (tilting) three times each, about 2 s a turn, ±25 – 30°**. These 18 s are enough. With left-right turns only, the angle about that axis stays unknown.
```
<build>/rgbd_slam_phone_align --server 127.0.0.1:9000                                       # live: attach after pressing start in run-real.sh --phone. Answers every 3 s and ends once the answer can be trusted
<build>/rgbd_slam_phone_align --bag artifacts/real/F.mcap --config configs/real.yaml       # a recording. --seconds S: only the first S s
```
When the answer cannot be trusted it says why and what to do (exit code 2): turned too little (angle σ > 1°) · camera and phone moved differently (rotation that does not match > 12 %) · the angle changed while turning (> 1.5°). A looseness of up to 2° goes unnoticed — and the answer is off by as much (1 – 2°).

Measured in the simulator (2026-12-22, three turns each, 26 s, the phone's time really 10 ms late):

| Strapped angle (roll · pitch · yaw) | Classroom · iPhone 100 Hz | Office · Android 200 Hz |
|---|---|---|
| straight 0 · 0 · 0 | 0.13° · 10 ms | 0.40° · 10 ms |
| flipped 180 · 0 · 0 | 0.07° · 10 ms | 0.39° · 10 ms |
| backwards 0 · 0 · 180 | 0.07° · 10 ms | 0.33° · 10 ms |
| on its side 90 · 0 · 90 | 0.17° · 10 ms | 0.31° · 10 ms |
| slanted 37 · -20 · 65 | 0.04° · 10 ms | 0.22° · 11 ms |

With one turn each it is still 0.2°; with left-right only it is 2.3° off and says "turned too little". The angle was found and used with a real iPhone too (2026-12-23); there is no true value, so by how many degrees it was off is unknown. The ICP jitter of three real D435 recordings gives 6 – 9 % of "rotation that does not match" in this formula.

Adding a phone to the simulator: `rgbd_slam_simulator --phone iphone|android --phone-rpy 37,-20,65 --wave 3` — a fake phone publishes `imu/data` through the real driver node (the true value is on `sim/phone`). It goes into `--record` too. Any body works; `--wave` is for hand-held bodies only.

### How to walk
Put tape on the starting point and measure two walls with a tape measure. For every walk: stand still for 5 s → turn left-right · up-down · sideways three times each, wide, ±25–30° in about 2 s, then start (with `--phone` this measures the phone's angle and time offset).

- Setup G: the SLAM Test panel on the page shows how far each axis was turned. When the angle is found it says "이제 걸으세요" (now walk) with two high tones — base_link → imu_link goes out on TF and ICP uses the gyro from then on. If it is not found within 30 s it says "아이폰 없이 가는 중" (going without the iPhone) with two low tones, and keeps collecting until it is found.
- Setups A · B: the page shows only "녹화만 (SLAM 에는 안 씀)" (recording only, not used by SLAM), without guidance or sound. The answer stays only in `handheld/phone_align` of the recording (up to 60 s) and is not used for SLAM or TF.

To measure again later: `rgbd_slam_phone_align --bag F.mcap --config configs/real.yaml`.

| Step | What to do | Go on when |
|---|---|---|
| 0. Smoke test | Turn it on and just hold it for 30 s → end | USB 3.x, camera · cloud · ICP at about 30 fps, the iPhone shows its fps, 0 dropped |
| 1. On the spot | 360° left → 360° right, twice | final angle within 3° |
| 2. Short loop | Around one 3 × 3 m corner, back to what you saw first | a loop is closed and the final position is within 10 cm |
| 3. Once around the classroom | Along the walls, back to what you saw first, twice | walls are single, and the two walls agree with the tape measure within 2 % |
| 4. The hard ones | Close to a white wall · turning fast | only record it |

If the new pinned build fails in steps 0–1, do not fix it: switch once to `PIN=1222 ./run-real.sh --phone` and record to the end (recordings of 1222 have no original images or lens values).

## Without depth: colour images only, or colour images + phone (visual_odometry)
```
./run-simulator-vizweb.sh --world classroom --odometry rgb-imu --phone iphone --config configs/app.yaml   # colour images + phone IMU: metres
./run-simulator-vizweb.sh --world classroom --odometry rgb --config configs/app.yaml                      # colour images only: scale unknown (metres with camera_height of configs/visual_odometry.yaml set to 1.3)
HEIGHT=1.3 IMU_XYZ=0,0,0.08 CALIBRATE=true ./tools/visual-real.sh artifacts/real/F.mcap     # a real recording: runs with the depth hidden and compares with the depth ICP
```
- No depth means no 2D · 3D map (cartographer · reconstruction): only `odom` and a map of feature points (in the place of `map_surface`, drawn by the 3D map of web and Qt). When the scale is unknown or tracking is lost, `visual odometry` in the diagnostics says so.
- Algorithm · parameters · measured values · limits: visual_odometry in the README of srf-localization. The simulated phone is 10 ms late, and the iPhone app is assumed to send acceleration without gravity (code — `simulator/main.cpp`).
- `rgbd_slam_visual_replay`: one recording with `--odometry rgb | rgb-imu | icp`. Lens values come from `camera/color/camera_info` of the recording, or else the factory calibration in `rgbd_slam/engine_options`. The phone's angle and time come from `tf_static`, or else `handheld/phone_align`. Scoring: `tools/visual_score.py`.
- **5 ms in the phone's time or 1° in its angle decide the result** (0.05 → 0.3 – 0.5 m). `tools/visual_calibrate.py` (`CALIBRATE=true`) refines them without a true value: the values where images and IMU disagree least. In the simulator, starting 2° · -1° · 1.5° · 4 ms off, it came back to within 0.4° · 0.4 ms (value written on 2026-12-23). Numbers of the recording it was refined on are flattering, so check the values found (`IMU_RPY` · `IMU_LATE`) on another recording.
- A real recording has no true value: the numbers of `visual-real.sh` are not errors but the difference from the depth ICP.

## Replay bench (deterministic comparison)
In the live simulator the error varies a lot with load and timing, even with the same seed and configuration (value written on 2026-12-23: 0.8 ~ 16 m) — so algorithms are compared by replaying recordings. Even in a replay, which load does not touch, a single hand-held camera loses its place: largest error 9 – 45 m (2026-12-22, three worlds · three ICP configurations, [by body](#by-body-simulator)).
- Recording: `rgbd_slam_simulator --record F.mcap --duration S --world W --body B` — without SLAM nodes (`EngineOptions::slam = false`) it stores camera clouds · tf (wheel odom of the turtlebot) · tf_static ·
  robot_description · sim/truth (the truth, with the 360° turns marked `spin`) · rgbd_slam/engine_options (the body's configuration as JSON). With one camera also colour images · lens values, with `--phone` also imu/data · sim/phone.
- Replay: `rgbd_slam_replay --bag F.mcap --params-file configs/variants/X.yaml` — runs the same nodes as the engine (`Engine`, `drivers = false`) with an inline executor on the clock of the recording and
  finishes every message before the next (cartographer `loop.synchronous`, waits for the points of the reconstruction node, fixed number of icp workers). Same file · same yaml → same RESULT (except the time columns).
- Configuration: `configs/cartographer.yaml` (the defaults — `run-simulator.sh` · `sim.sh` use the same through `--config configs/app.yaml`. `run-simulator-vizweb.sh` does not pass it: add `--config configs/app.yaml` at the end to see the same values); the variants `configs/variants/*.yaml` extend it and change one thing.
- ICP odom: the live simulator, when given `--config`, uses the file for the body (hand-held RealSense bodies = `configs/icp_odometry.yaml` with ground separation, handheld_lidar = `configs/icp_odometry_lidar.yaml` CT-ICP, turtlebot = wheel odom). A replay is told with `--icp-params` (without it, the node's defaults); variants to compare are in `configs/icp_variants/`.
  Values that differ by body (search window · height band · visual_topic) stay in the code (robots/*.cpp) and not in a yaml (a yaml is stronger than the code and would apply to every body).
- World seed: `--seed` sets not only the sensor noise but also the looks of the objects in the world (which shape and color of its file each one gets). Places, door angles and walls are written in the world file (`srf-simulator/data/worlds/*.yaml`) and stay the same for every seed. Recordings made before 2026-12-25 have worlds built by code (bumpy walls, doors and pucks placed by the seed), so the same `s42` has a different world than a new recording.
- Imitating the real device (fitted to real D435 recordings of 2026-12-22): depth 424×240 · a cloud for every frame that comes (30 Hz), depth noise (Simulator in the realsense-srf README), the tremor of the hand-held body (simulator/robots/hand_tremor.hpp — position · tilt · heading,
  follows `--seed`), speeding up and slowing down in turns (walker.hpp `surge`). `--no-noise` switches off depth noise and hand tremor. sim/truth is x · y · z · yaw · roll · pitch of the shaken body. The difficulty differs from earlier recordings, so do not compare the numbers directly.
- Classroom (`--world classroom`): the path of real recordings (2026-12-22, 171532 · 172113 · 181941 · 182236) moved into an 11 × 17 m room, once around, 60 m — 0.67 m/s, camera 20° down (change it with `--tilt-deg`), passing a whiteboard wall 1 m to the side for 14 m. `--walk once --duration 118` is once around.
- Points outside the colour view: `--allow-no-texture-points` puts the whole depth view (90°) into the cloud (rgb 0 = no colour), so one recording can compare with and without. On the real device: `pointcloud.allow_no_texture_points` of `configs/realsense_real.yaml` (off by default).
- World files: `configs/simulator/worlds/*.yaml` hold the things of the world and the body with its start and height; `--world FILE.yaml` takes another one. Edit by hand or with `srf_simulator_editor FILE.yaml`. The path stays in simulator/routes.hpp: after moving the start or a wall, run the `rgbd_slam` test (it walks every path). A file with another name has no path, so the body stands still.
- Each world (`--world office | coworking | maze | classroom`) has its path (simulator/routes.hpp): loops close, and there are 360° turns on the spot (slow · fast) · looking left and right · turning round and walking back.

## Bodies (`--body`)
| Body | Sensors | odom | Cloud (SLAM input) |
|---|---|---|---|
| handheld | one RealSense (front, 10° down — 20° in classroom, `--tilt-deg`) | ICP | camera/depth/color/points |
| handheld2 | two RealSense (front + 60° left, same instant — 10 Hz) | ICP | merged/pointcloud (point_cloud_merge) |
| handheld4 | four RealSense (0 · 90 · 180 · 270° = a 360° depth ring, same instant — with four, 30/5 = 6 Hz) | ICP | merged/pointcloud |
| handheld_lidar | one 3D lidar (like a Livox Mid-360: 360° × -7 ~ 52°, 10 Hz · 20 000 rays, at 1.42 m, tilted 30° forward) | ICP | livox/lidar (straight to cartographer, no reconstruction) |
| turtlebot | one RealSense (0.3 m high) | wheels + gyro | camera/depth/color/points |
| turtlebot2 | two RealSense, front and back (0.3 m, alternating — 15 Hz each) | wheels + gyro | merged/pointcloud (motion compensated with the wheel odom) |

- The 3D lidar is `sensors/lidar_3d.hpp` of srf-simulator (the `SimulatedLidar3d` plugin): rays against the physics shapes of the world (MuJoCo) (`RaySnapshot::rays` = mj_multiRay), shot from the pose of every step (10 ms), so the motion within a frame is smeared.
  Fields x · y · z · intensity · time (seconds since the start of the frame — the same name as velodyne/rslidar, for motion compensation — used by `continuous_time` of the ICP). intensity is 0 (the shapes have no reflectivity).
  Pattern `--lidar-pattern nonrepetitive` (default: one turn per frame + a golden-ratio sequence in height, shifted in azimuth every frame, so it gets denser the longer you look) · `rings` (spinning, `--lidar-rings 32` lines), `--lidar-rays 20000`.
- handheld_lidar has no 3D surface (map_surface): the TSDF only takes what is in front (z > 0), like a camera — it will be switched on once 360° can be split into faces.
- `walk_check --cloud <topic>` gives the real Hz and number of points of that cloud, and in the summary also the odom error (without SLAM correction).
- Errors by body: [measured](#by-body-simulator).

## Layout
- engine/: RealSenseNode · reconstruction · cartographer (points only, delta cost weight 0, `visual_topic`) · map nodes. The odom of hand-held bodies is point cloud ICP (`icp_odometry` of srf-localization): odom → base_footprint (x · y · yaw on the floor) → base_link (height · tilt). Wheeled bodies use wheel odom.
  The search window of cartographer depends on the body: hand-held camera 0.1 m · 6°, turtlebot 0.2 m · 20°, 3D lidar 0.5 m · 29°. The real device does not match every frame to the map and corrects only at loops (`configs/cartographer_real.yaml`).
- simulator/: worlds · rendering · truth view (srf-simulator) and the simulated RealSense (realsense-srf/simulator) belong to the libraries. Here are robots/ (bodies) · walker.hpp (a person following waypoints) · routes.hpp (the path of each world) · main.cpp (puts it together).
- real/: the app for the real device (real_app.cpp) · measuring the floor (floor_pose.hpp) · a fake camera (for tests).
- tests/walk_check.cpp: compares the truth (sim/truth) with map → base_footprint. tests/merge_check.cpp: whether the merged clouds of two cameras fit each other.
- tests/rgbd_slam.cpp · tests/phone_align_test.cpp: ctest `rgbd_slam` — the walker, hand tremor, that doors and furniture do not block the path, measuring the floor, finding the phone's angle.
- Tuning: `configs/cartographer.yaml` (above). Log of match scores: `SRF_CARTOGRAPHER_MATCH_DEBUG=1`.
- Build: `./build.sh [simulator|viz-web|real|tests|replay]`. The run scripts call it first (except run-real.sh).

## Measured
On a laptop. Not measured yet on a small computer such as a Raspberry Pi.

### Real camera: a maze (2026-12-23)
7 recordings of walking a 380 × 440 cm maze (the size we were told — not checked with a tape measure yet) with a D435 in the hand, each replayed 3 times with setup G and slightly different cell sizes (with loops).
Success = against the shape of the maze, heading error at most 5° and position error at most 30 cm.

| | Success | Largest heading error: median · worst | Largest position error: median · worst |
|---|---|---|---|
| G, gyro bias held fixed (the current setup) | 18 / 21 | 3.3° · 7.5° | 16 · 48 cm |
| G, bias learned (the setup before) | 13 / 21 | 4.0° · 10.7° | 25 · 49 cm |

- The three failures of the current setup are all one recording. Of the five extra successes, three come from another recording that barely crosses the 30 cm line, so do not take them at face value.
- 6 of the 7 recordings had already been seen while tuning the gyro.
- A · B were not measured by this criterion. When 7 maze recordings of the same day (one differs from those above) were replayed once each, so badly broken that the four sides could not be measured were: A 2, B 1, G (bias learned) 0.

### Simulator: the same maze (2026-12-23, 8 seeds each)
Same criterion as above, compared with the true pose.

| Path | Setup | Success | Largest position error: median (worst) | Largest heading error: median (worst) |
|---|---|---|---|---|
| inside the maze only | A | 8 / 8 | 6.1 (8.5) cm | 1.4 (2.2)° |
| inside the maze only | G | 8 / 8 | 5.9 (8.5) cm | 1.0 (2.1)° |
| from outside to inside | A | 0 / 8 | 674 (867) cm | 25.5 (39.4)° |
| from outside to inside | G | 7 / 8 | 17.6 (33.1) cm | 1.7 (4.1)° |

The simulator is easier than reality: on the path inside the maze the walls spread by 4.3 – 5.8 cm in reality, 2.1 – 2.3 cm in the simulator.

### By body (simulator)
Map error, mean / largest (m). 2026-12-22, seed 42, replayed once each, `variants/baseline.yaml` + the ICP file of the body. The simulator (depth noise · hand tremor · wall waviness) and the search windows have changed since, so today's values differ — look only at the differences between bodies.

| Body | office | coworking | maze |
|---|---|---|---|
| handheld | 6.87 / 37.9 | 14.4 / 28.6 | 8.88 / 17.7 |
| handheld2 | – | 6.69 / 14.3 | – |
| handheld4 | 10.3 / 26.4 | 1.36 / 3.06 | 0.09 / 0.31 |
| handheld_lidar | 0.08 / 0.43 | 0.11 / 0.43 | – |
| turtlebot | 2.79 / 10.7 | 2.99 / 9.72 | 0.27 / 0.64 |
| turtlebot2 | – | 0.45 / 0.90 | – |

– = not measured. A single hand-held camera lost its place in all three worlds.

## What does not work yet
- **Turning at about 80 °/s with nothing but a white wall in view (0.35 – 1.1 m ahead)** breaks it without the gyro (2026-12-23, three real recordings; so did one where a person hid almost all of the depth). G, with the gyro, did not break on any of the four.
- **When a person walks towards the camera** the pose is dragged along: without the gyro by up to 1.5 m in real recordings. How much with the gyro on was not measured on a real recording. Nothing filters this out yet.
- The two checks against joining two places that only look alike (`loop.visual_confirm` · `loop.visual_robust_kernel`) are off by default. There is no recording of look-alike corridors, so they could not be measured.
- When the height is off by more than 0.5 m it does not come back, even when the floor is seen again.
- The maze was not measured with a tape measure, so why its short side comes out about 5 cm short is unknown.
