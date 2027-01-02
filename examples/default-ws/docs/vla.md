English · [한국어](vla_KO.md)

# VLA: red/blue cube policy, 4 Hz action chunks

> The VLA is a **learned action policy**. Like an LLM, it does not write plan text.
> `vla_node` (C++) owns the 4 Hz timing, the queue and safety. The Python sidecar only runs the model's `forward`.

## 1. Sources

| File | Role |
|---|---|
| `engine/nodes/vla/vla_node.cpp` | Collect observations, call `/plan`, 4 Hz queue, safety, status |
| `engine/nodes/llm_input/llm_input_node.cpp` | `vla_pick` → `vla/command` |
| `tools/vla_server.py` | waffle-color policy HTTP sidecar (`/plan`) |
| `tools/learning/color_imitation.py` | `ColorPolicy`: color block position + learned weights |
| `tools/learning/policy.py` | Upper VLA encoder (`Policy`) |
| `tools/ai-sidecars.sh` | Start and stop the sidecars on the PC |

The server reads model files from `artifacts/models/vla/` (its default paths). This tree has no model files.

## 2. Path

```text
LLM intent=vla_pick target="red block"
  → vla/command (String)
    → vla_node worker
      observations:
        camera/color/image_raw  (latest frame, base64)
        joint_states            (joint1..joint4, gripper_left_joint)
        odom                    (linear.x, angular.z)
        robot_context           (string, passed through)
        state = [v, w, j1, j2, j3, j4, gripper]   (7)
      → POST http://127.0.0.1:8765/plan
          {image_b64, encoding, width, height, instruction, state, context}
            → ColorPolicy.plan()
              → 92 x 7 actions (base v/w + 4 joints + gripper)
      → split actions_flat into groups of 7 → Action
      → 4 Hz timer: take one action from the queue each tick
        cmd_vel_nav        (v, w)
        arm_joint_command  (JointState, 5 joints)
      → vla/status (String JSON)
```

The `instruction` is chosen by color. `red` or `빨` → the red sentence. `blue` or `파` → the blue sentence. Otherwise the target is used as is. The sidecar returns 400 if the text is not red or blue.

## 3. Timing and queue (important)

- **`vla_node`'s timer keeps the time.** The default period is 0.25 s (4 Hz).
- Model inference runs on the worker thread. One call returns a 92-step (23 s) chunk.
- Every `SRF_DEFAULT_WS_VLA_REPLAN_STEPS` steps (default 8), the queue is cleared and the plan is redone from the latest camera, joints and odom.
  If the value is 0, one chunk runs to the end open-loop.
  During a replan the base stops. The arm keeps its last command.
- Slow inference does not block the control loop. If the queue is empty, no command is sent.
- When the chunk ends, the base stops and arm control goes back to `joint_trajectory_controller`.
- The OpenCR/motor servo loop is faster (100 Hz) and holds or interpolates the 4 Hz targets. (I did not check this value in code.)

## 4. Safety

- Joint limits (`kJointLimits` in `vla_node.cpp`, same values as `actions.py`): j1 ±2.827, j2 [-1.791, 1.571], j3 [-0.942, 1.382], j4 [-1.791, 2.042], gripper [-0.010, 0.019]. Values are clamped before sending.
- Base: `|v| ≤ 0.26`, `|w| ≤ 1.82`. Values are clamped before sending.
- The arm gets `arm_joint_command_mission`, which wins over MoveIt in `joint_state_mux` (50 over 10). The sliders of the page win over both (100).
- `vla/stop` service: clears the queue and sets the base to zero. The arm is free 0.5 s after the last command. It does not touch MoveIt or nav goals.
- If the sidecar takes longer than `timeout_s` (default 180 s), the request ends with `error`. If the reply has no `actions_flat`, or its length is not a multiple of 7, it also ends with `error`.

## 5. Model

`context` holds the `robot_context` JSON as a string (TF, URDF size, lidar, camera, arm, wheels, battery). **The sidecar (`vla_server.py`) does not read `context` today.** It uses only the image, the instruction and `state`.

```text
waffle-color-73.npz  (color trajectory head)
  parent: waffle-hf-vla.pt
  backbone: SmolVLM2-500M-Video-Instruct (4cde9d2...)
  input: starting RGB + English instruction ("Pick up the red/blue cube...") + state 7
  output: 92 x 7 (4 Hz)
```

- **Red and blue only.** The yellow puck goes through `pick` (deterministic MoveIt).
- `image_features()` in `color_imitation.py` finds the block in the image by the color in the instruction. If fewer than 50 block pixels are found, it raises `ValueError`, and the sidecar returns HTTP 400.
- If `parent_sha256` does not match, the model fails to load (`color_imitation.py`).
- Training used the Isaac Sim view from a D435 in front of the robot. The lighting and geometry differ from the SRF simulator D435, so a plan can be wrong. The policy does not guarantee success.
- On CPU or MPS, 500M-parameter inference is not real-time at 10 Hz. The chunk queue keeps the timing.

## 6. Running the sidecar

The robot (Pi) has no torch or transformers. **Run the sidecar on the PC, and the robot connects to the PC's LAN IP.** If the Pi and the PC are separate, always use `--host 0.0.0.0`.

```bash
# Start the LLM/VLM/VLA sidecars together on the PC (the first run creates the venv)
tools/ai-sidecars.sh start
tools/ai-sidecars.sh status

# Run only the VLA server directly (paths relative to the app)
tools/vla-venv/bin/python tools/vla_server.py --host 0.0.0.0 --threads 8
# [vla_server] ready http://0.0.0.0:8765/plan
```

- If the venv does not exist, `ai-sidecars.sh` creates it and installs `transformers==5.10.4` and `num2words`. It does not install torch or torchvision. Those must already be present.
- `vla_server.py` does not start if the `--learning-dir` (default `tools/learning`), `--parent` or `--color` path is missing.
- Model cache (`HF_HOME`): `artifacts/models/vla/hf-cache`. If that path does not exist and `~/.cache/huggingface` does, `ai-sidecars.sh` creates a symlink.

On the robot:

```bash
SRF_DEFAULT_WS_VLA_URL=http://10.2.150.129:8765/plan ./build/srf_default_ws_real
```

The default is `http://127.0.0.1:8765/plan` (`engine/engine.hpp`).

If the PC firewall (UFW) is on, open port 8765.

```bash
sudo ufw allow from 10.2.150.0/23 to any port 8765 proto tcp
```

Deterministic `pick`/`place` runs without the VLA.

Model and cache locations:

```text
artifacts/models/vla/waffle-hf-vla.pt
artifacts/models/vla/waffle-color-73.npz
artifacts/models/vla/hf-cache/   # SmolVLM2 weights (HF_HOME)
```

## 7. Request and response example

Request:

```json
{
  "image_b64": "...",
  "encoding": "rgb8",
  "width": 160,
  "height": 120,
  "instruction": "Pick up the red cube and place it on the green square.",
  "state": [0.0, 0.0, 0.02, -0.1, 0.2, 0.1, 0.008],
  "context": "{...robot_context JSON...}"
}
```

Response:

```json
{"ok":true,"instruction":"Pick up the red cube...","steps":92,
 "actions":[[...7...], ...],
 "actions_flat":[...644 numbers...]}
```

`vla_node` splits `actions_flat` into groups of 7 and makes 92 `Action`s. An error reply is `{"ok":false,"error":"..."}` with HTTP 400.

## 8. Limits and next steps

- The public HF model `anuaju/smolvla_openmanipulator` was trained on an external table camera, so it does not fit our D435 as is. If needed, fine-tune it on our simulated D435 demonstrations.
- The VLA's successful pick/place has not been measured on a real robot yet. What is confirmed so far is: loading and answering in the sidecar, the `vla_node` path, and the 4 Hz queue, limits and status.
- The yellow puck uses `pick` (deterministic MoveIt). The VLA is for the red/blue learned policy.

## 9. VLA and MoveIt

`vla_node` **does not send MoveIt goals.** (`vla_node.cpp` has no MoveIt calls.)

- The VLA sidecar returns a `92 x 7` action chunk (base v/w + 4 joints + gripper).
- `vla_node` publishes `cmd_vel_nav` (Twist) and `arm_joint_command` (JointState) directly, on a 4 Hz timer.
- MoveIt goals (`move_action`, see [srf-manipulation](../../../libs/srf-manipulation/README.md)) are used by the deterministic pick/place in `pick_place` ([manipulator.md](manipulator.md)).

So the VLA is not a high-level planner that hands target poses to MoveIt. It is a learned low-level action policy. To use target poses, the action head would need to be retrained to output TCP poses or waypoints, and `vla_node` would then send those targets as `move_action` goals. Turning the current joint output into MoveIt goals would need a separate IK step, and it would throw away the learned trajectory.

- Safe deterministic pick/place: `pick_place` → MoveIt
- Learned red/blue cube pick: `vla` → joint action chunks (no MoveIt)
