English · [한국어](README_KO.md)

# How AI commands are handled (LLM / VLM / VLA / manipulator)

> **In one sentence:** the LLM only decides *what* to do. The motors, the arm and the driving
> are run by `pick_place`, `nav_behavior`, `vla_node` and `robot_status`, which act the same way every time.
> With the default `SRF_DEFAULT_WS_LLM_MODE=llm`, the LLM picks the intent first.
> Keyword rules handle `stop` and `arm_preset` first, and they are the fallback when the LLM fails.

## 1. Why it is split this way

| Choice | Reason |
|---|---|
| The LLM is only a router | A small model cannot write joint trajectories reliably. It only gives an intent and parameters. |
| Keyword rules first, LLM second | Common commands run at once, with no model needed. |
| Pick and place are separate | Picking is approach plus grasp. Placing is choosing a spot plus release. The failures happen at different steps. |
| Floor and body are place targets | "Floor" and "my body" are two destinations for the same place plan. |
| VLA is a separate node | The learned policy runs at 4 Hz in C++ with its own queue and safety checks. Python only does the forward pass. |
| VLM only answers questions | Putting image descriptions into the control loop would make the robot unpredictable. |

## 2. The whole path

```mermaid
flowchart LR
  U["Browser AI panel<br/>viz/web/www/plugins/ai.js"] -->|WebRPC llm/command| W["viz-web"]
  W -->|service llm/command| L["llm_input"]
  L -->|keyword rules| R["command_rules"]
  L -->|LLM intent| O["Ollama via llm_server.py"]
  L -->|drive / turn / dance| B["cmd_vel_nav"]
  L -->|arm_preset| M["MoveGroup move_action"]
  L -->|buzzer| S["RobotStatus buzzer/melody"]
  L -->|pick / place| P["pick_place"]
  P -->|nav2| N["nav2"]
  P -->|MoveIt move_action| M
  L -->|hide / approach| H["nav_behavior"]
  L -->|vlm/query| V["vlm"]
  L -->|vla/command| A["vla"]
  A -->|4 Hz arm commands| B
```

| Layer | Where | Role |
|---|---|---|
| Framework | [srf-engine](../../../libs/srf-engine/README.md) | Node, service, topic, action, TF |
| Robot app | `engine/` | Hardware and AI and command nodes, put together |
| Simulator | `simulator/` and [srf-simulator](../../../libs/srf-simulator/README.md) | Robot, world, sensors, Qt view |
| Web | `viz/web/` | WebSocket RPC and the AI panel |
| Model sidecars | `tools/` | PyTorch and Transformers wrapped as HTTP servers |

## 3. Commands

The examples are grouped in four sets. See [commands.md](commands.md) for the full list.

| Group | Examples | Plan |
|---|---|---|
| [Manipulator (20)](commands.md#1-manipulator-20) | "pick up the yellow puck in front" · "put it on my body" · "fold the arm" | `pick target=yellow` · `place target=body` · `arm_preset stow` |
| [Driving (20)](commands.md#2-driving-20) | "forward 1 m" · "turn left 90 degrees" · "stop" | `drive forward 1.0m` · `drive left 90°` · `stop` |
| [Entertainment (30)](commands.md#3-entertainment-30) | "dance" · "spin" · "bow" · "wave" | `dance style=dance` and so on |
| [Buzzer (20)](commands.md#4-buzzer-20) | "mario death sound" · "success sound" · "beep" | `buzzer mario_death` and so on |

## 4. LLM intent to tool

| Intent | Parameters | Handled by | Service or topic |
|---|---|---|---|
| `drive` | `meters`, `direction` | `start_drive` / `start_turn` | `cmd_vel_nav` |
| `dance` | `style` | pattern for 100 ms (some use arm commands) | `cmd_vel_nav`, `arm_joint_command` |
| `arm_preset` | `preset` (home or stow) | MoveGroup preset | `move_action` |
| `buzzer` | `melody` | melody sequencer | `buzzer/melody` |
| `pick` | `target` (color) | approach, then MoveIt pick | `pick/command` |
| `place` | `target` (floor or body) | place | `pick/command` |
| `hide` | none | nav2 to a free cell behind a wall | `nav/hide` |
| `approach` | none | stop 0.28 m from a wall using lidar | `nav/approach` |
| `vlm_query` | `question` | image question and answer | `vlm/query` |
| `vla_pick` | `target` | learned policy, 4 Hz chunks | `vla/command` |
| `stop` | none | stop drive, arm, nav and VLA | `vla/stop`, `pick/stop`, `nav/stop` |
| `unsupported` | none | rejected | none |

`llm/status` shows `source` as `rule` or `llm`, so you can see which path ran.

## 5. Service names

SRF does not add a namespace to service names. The name you give is the name that is registered.

| Kind | Examples |
|---|---|
| Subsystem API | `llm/command`, `pick/command`, `nav/hide`, `vla/command`, `vlm/query` |
| Node internal | `move_group/scrub` |
| Older flat names | `buzzer`, `buzzer/melody`, `arm/stop` (in `robot_status`) |

## 6. How the arm picks up an object

1. `pick` goes to `pick/command`, and the `pick_place` worker takes it.
2. If the object is more than 0.80 m away, nav2 drives to a standoff in front of it.
3. Within 0.80 m, the robot moves in with local steps.
4. MoveIt runs the joint-space steps (`move_action`): approach, descend, close, lift.
5. The result's `error_code` is checked. An error is sent on `pick/status`.

Details: [manipulator.md](manipulator.md).

## 7. Documents

- [commands.md](commands.md): the example commands, grouped in four sets
- [llm.md](llm.md): keyword rules, Ollama schema, worker and status, routing
- [vlm.md](vlm.md): `vlm_node` and the SmolVLM2 sidecar, image question and answer
- [vla.md](vla.md): `vla_node` at 4 Hz, the waffle-color sidecar
- [manipulator.md](manipulator.md): pick and place, nav2 approach, MoveIt, sim grasp
- [nav.md](nav.md): drive and turn, wall approach, hide
- [buzzer.md](buzzer.md): OpenCR `B,Hz,ms`, melodies, sim audio
- [simulator.md](simulator.md): dragging objects, heights, the D435 camera
- [onnxruntime.md](onnxruntime.md): RL navigation with ONNX Runtime

## 8. Run

```bash
./run-simulator-vizweb.sh                 # simulator on :9000 and web viewer on :8080
./tools/ai-sidecars.sh start              # VLA :8765, VLM :8766, LLM gateway :8767
./tools/ai-sidecars.sh status
./tools/ai-sidecars.sh stop
```

Run these from the `default-ws` folder. The sidecars bind to `0.0.0.0` by default, so the robot can reach them.
Model files are not in this checkout. See [vla.md](vla.md) and [vlm.md](vlm.md) for where the code loads them from.

## 9. Tests

```bash
./run-tests.sh
```

The command examples are checked in `tests/test_commands.cpp`.

## 10. Current limits

- The 12 cm puck is too big for the 4 cm gripper. A 4 cm × 12 cm yellow puck was added for testing.
- A real pick uses the D435 detector to set the gripper width. An object wider than the gripper's maximum opening (about 6.2 cm) is refused. Detection works for red, yellow and blue only.
- The simulator grasp is a kinematic attach, not real friction or slip.
- `hide` and the nav2 approach need a map and localization. If the map does not match the world, nav2 can keep replanning and fail after 90 s.
- The VLA model `waffle-color-73` works for red and blue only. It was trained on an Isaac robot's camera view, so the simulated D435 can give odd plans. Use `pick` for yellow pucks.
- The VLA sidecar runs a 500M model on CPU or MPS. It is not real time at 10 Hz. A chunk queue keeps the timing.
- `dance` holds the command queue for 2 to 8 seconds. `stop` cancels it at once.
