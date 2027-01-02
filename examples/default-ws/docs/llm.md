English · [한국어](llm_KO.md)

# LLM: command parser / router (LLM first, rules as fallback)

> The LLM **does not control the motors.** It turns a sentence into `{intent, parameters}` JSON.
> The C++ router then sends that to the existing services and actions.
> With the default `SRF_DEFAULT_WS_LLM_MODE=llm`, every command goes to Ollama first **except stop and arm_preset**.
> The rules are the fallback when the LLM fails or returns `unsupported`.
> With `SRF_DEFAULT_WS_LLM_MODE=rule`, a sentence that matches a rule runs without the LLM.

## 1. Sources

| File | Role |
|---|---|
| [command_rules.cpp](../engine/nodes/llm_input/command_rules.cpp) | keyword rules, deterministic parser (`parse_command`) |
| [llm_input_node.cpp](../engine/nodes/llm_input/llm_input_node.cpp) | kSchema, system prompt, rule vs. LLM choice, worker, dispatch, drive/turn/dance |
| [llm_plan.cpp](../engine/nodes/llm_input/llm_plan.cpp) | parser for the LLM reply content and plan (`srf_engine::Json`, strips code fences) |
| [llm_client.cpp](../engine/nodes/llm_input/llm_client.cpp) | `/api/chat` request body + reply content |
| [http.hpp](../../../libs/srf-engine/include/srf_engine/util/http.hpp) | HTTP/1.1 POST/GET with no dependencies (shared srf helper) |
| [viz/web/main.cpp](../viz/web/main.cpp) | `llm/command` RPC bridge |
| [ai.js](../viz/web/www/plugins/ai.js) | AI panel, buttons, `llm/status` display |
| [llm_server.py](../tools/llm_server.py) | PC-side LLM gateway (in front of Ollama) |
| [commands.md](commands.md) | table of the 90 command examples |

## 2. Flow

```text
browser ai.js
  host.callService('llm/command', {text})
    → viz-web RPC
      context.services().call<String,String>('llm/command', text)
        → llm_input::handle_command
          → queue + worker
            → stop: stop at once
            → arm_preset rule matches: handled by the rule
            → otherwise POST /api/chat (mode=llm, default)
              ├─ success: source="llm" (source="llm+rule" if arm_preset's value was empty and filled from the rule)
              ├─ unsupported: source="llm+rule", rule fallback
              └─ server or parse failure: source="rule" if a rule matches, otherwise error
            → parse_plan + apply_direction_hint + apply_parameter_hints
            → dispatch
```

- The service returns **accepted + request_id** at once, and the worker does the work.
  The exception is `stop` / `정지` / `멈춰`, which stops inside the service call.
- Progress and results go out as a `llm/status` String JSON.
- The `source` field of `llm/status` says where the plan came from. It is `"rule"`, `"llm"`, or `"llm+rule"`.
- `llm/command` is only a service name. It is not linked to the `llm_input` node name automatically.
  SRF service names are global, and ROS 2 namespaces are not resolved automatically ([srf-engine README](../../../libs/srf-engine/README.md)).

### Example: the rule handles it first

```text
"팔 접어"  ("fold the arm")
  → parse_command
    → {"intent":"arm_preset","preset":"stow"}
  → llm/status {stage:"plan", source:"rule", via:"rule (arm preset)", plan:{...}}
  → MoveIt stow
```

### Example: the LLM path

```text
"내 몸에 올려놔"  ("put it on my body")
  → LLM → {"intent":"place","target":"body"}
  → llm/status {stage:"plan", source:"llm", plan:{...}}
  → pick/command {"action":"place","target":"body"}
```

### Example: the LLM returns unsupported

```text
"앞으로 1m"  (assume the LLM returned unsupported)
  → rule: {"intent":"drive","direction":"forward","meters":1.0}
  → llm/status {stage:"plan", source:"llm+rule", plan:{...}}
```

## 3. Rules and examples

`command_rules.cpp` splits sentences by groups of keywords. The rules have no numbers.
The 90 examples (manipulator 20 + driving 20 + entertainment 30 + buzzer 20) are in
[tests/test_commands.cpp](../tests/test_commands.cpp), and the table is in [commands.md](commands.md).

| Category | Example | Result |
|---|---|---|
| Manipulator | `앞에 있는 노란색 퍽을 집어 올려` | `pick yellow` |
| | `내 몸에 올려놔` | `place body` |
| | `팔 접어` | `arm_preset stow` |
| Driving | `앞으로 1m` | `drive forward 1.0` |
| | `왼쪽으로 90도` | `drive left 90` |
| | `멈춰` | `stop` |
| Entertainment | `춤춰` | `dance dance` |
| | `빙글빙글 돌아` | `dance spin` |
| | `인사해` | `dance bow` |
| | `노래부르면서 춤춰` | `dance show` |
| | `손 흔들어` | `dance wave` |
| Buzzer | `마리오 죽을 때 효과음` | `buzzer mario_death` |
| | `성공음` | `buzzer success` |
| | `삐 소리` | `buzzer beep` |

### Why the order matters

```text
1. stop
2. arm_preset (when an arm word is present)
3. place body (몸/상판/deck/body)
4. place floor (바닥/내려놔/put down)
5. pick (집/잡/픽/pick/grab/lift)
6. hide (숨/안 보이/가려)
7. approach (벽/wall/붙어/가까이)
8. buzzer (마리오/성공/경고/삐)
9. dance (쇼/웨이브/춤/빙글/흔들/인사/축하)
10. drive (direction + number)
```

- `팔 숨겨` must be checked before hide, so it becomes arm stow.
- `내 몸에 올려놔` must be checked before pick, so it becomes body place.
- `빙글빙글 돌아` must be checked before drive turn, so it becomes dance spin.
- `축하해` (dance) and `축하음` (buzzer success) are told apart by `음` / `소리`.

For more edge cases, see [commands.md](commands.md#5-rule-matching-order-important).

## 4. Schema

The `kSchema` in `llm_input_node.cpp` is sent to Ollama as `format`:

```json
{
  "type": "object",
  "properties": {
    "intent": {"type": "string", "enum": [
      "drive","arm_preset","stop","buzzer","pick","place",
      "hide","approach","dance","vlm_query","vla_pick","unsupported"]},
    "meters": {"type": "number"},
    "degrees": {"type": "number"},
    "direction": {"type": "string", "enum": ["forward","backward","left","right"]},
    "preset": {"type": "string", "enum": ["home","stow"]},
    "melody": {"type": "string", "enum": ["mario_death","success","alarm","beep"]},
    "style": {"type": "string", "enum": ["dance","spin","wiggle","bow","celebrate","show","wave"]},
    "question": {"type": "string"},
    "target": {"type": "string"}
  },
  "required": ["intent","meters"]
}
```

- `meters` is **required**. It is 0 when the intent is not drive. An early version of gemma3:4b left `meters` out, which caused `drive에 meters가 없다`. Making it required and adding "Always include meters" to the prompt fixed it.
- `place` takes `target` = `floor` (default) or `body` (the robot's deck).
- `dance` takes `style` = `dance` (default), `spin`, `wiggle`, `bow`, `celebrate`, `show`, or `wave`.
- `vla_pick` is only for the learned VLA (red/blue). `pick` is the deterministic manipulator.

## 5. Plan examples

```json
{"intent":"drive","meters":1.0,"direction":"forward"}
{"intent":"drive","meters":0.5,"direction":"backward"}
{"intent":"drive","meters":0,"direction":"left","degrees":90}
{"intent":"dance","meters":0,"style":"spin"}
{"intent":"arm_preset","meters":0,"preset":"home"}
{"intent":"buzzer","meters":0,"melody":"mario_death"}
{"intent":"pick","meters":0,"target":"yellow"}
{"intent":"place","meters":0,"target":"floor"}
{"intent":"place","meters":0,"target":"body"}
{"intent":"hide","meters":0}
{"intent":"approach","meters":0}
{"intent":"vlm_query","meters":0,"question":"what do you see?"}
{"intent":"vla_pick","meters":0,"target":"red block"}
```

`apply_direction_hint()` fixes left/right/back/turn/degree words in a fixed way, so the model does not
label "오른쪽으로 45도" as `arm_preset`. Example: `오른쪽으로 45도` → `direction=right, degrees=45`.

`apply_parameter_hints()` fills required values when the intent is right but a value is empty
(example: in `팔 접어`, an empty `preset` becomes `stow`).

## 6. Routing (dispatch)

```cpp
if (intent == "drive") { ... start_drive / start_turn ... }
if (intent == "dance") { ... dance(id, style) ... }
if (intent == "arm_preset") { ... send_arm_preset ... }
if (intent == "stop") { emergency_stop(); }
if (intent == "buzzer") { play_melody(name); }
if (intent == "pick" || intent == "place") {
  call_optional("pick/command", {action, color, target});
}
if (intent == "hide" || intent == "approach") {
  call_optional(intent == "hide" ? "nav/hide" : "nav/approach", {});
}
if (intent == "vlm_query") { call_optional("vlm/query", {question}); }
if (intent == "vla_pick")  { call_optional("vla/command", {target}); }
```

## 7. drive / turn

- `start_drive(id, meters, sign)`:
  - The distance is clamped to 0.05 to 5.0 m.
  - Saves the odom start point and sends `cmd_vel_nav` linear `0.15 * sign` (negative for backward).
  - Distance = hypot(odom - start). Sends zero when the target is reached.
  - If the robot moves less than 1 cm in 2 seconds, it stops with `drive stalled (collision?)`.
  - 30 s timeout (`drive timeout`).
- `start_turn(id, left/right, degrees)`:
  - The angle is clamped to 5 to 360 degrees.
  - Saves the odom yaw start point, `angular = ±0.8 rad/s`.
  - Stops when `|wrap(yaw-start)| >= target`. 2 s stall and 30 s timeout apply.
- In both cases the command goes `cmd_vel_nav` → twist_mux → velocity_smoother → collision_monitor → `cmd_vel`.

### Examples

```text
"앞으로 1m"  ("1 m forward")
  executing {tool:"drive", direction:"forward", meters:1.0}
  done      {distance:1.01}

"왼쪽으로 90도"  ("turn left 90 degrees")
  executing {tool:"turn", direction:"left", degrees:90}
  done      {degrees:90.2}
```

## 8. dance

`dance` is a short open-loop sequence that publishes `cmd_vel_nav` every 100 ms.
It is **time-based**, not based on an odom target.

| style | duration | pattern |
|---|---|---|
| `dance` | 4 s | `linear=0.07*sin(3t)`, `angular=0.7*sin(6t)` |
| `spin` | 3 s | `angular=0.9` |
| `wiggle` | 3 s | `angular=±0.8` (0.4 s) |
| `bow` | 2 s | `linear=±0.07` (0.4 s) |
| `celebrate` | 3 s | `success` melody + dance |
| `show` | 8 s | drive dance + `party` melody + 5-joint wave |
| `wave` | 3 s | in place + 5-joint wave |

- `show` and `wave` send `arm_joint_command_mission` at 5 Hz. `joint_state_mux` lets it win over MoveIt until 0.5 s after the last one.
- `정지` / `stop` → `emergency_stop()` → `dance_cancel_=true` → zero at once.
- The worker is busy during a dance, so the next command waits until it ends.
- collision_monitor can stop the robot first if it sees a wall.

## 9. arm_preset

- Sends a goal with `preset=home|stow` to MoveIt's `move_action` (`srf_manipulation::MOVE_ACTION`).
- The result goes to `llm/status` as feedback (`moveit`) and a final done or error.

## 10. Status and errors

| Situation | status |
|---|---|
| Empty command | `{"accepted":false,"error":"빈 명령"}` |
| A rule handles it | `stage:"plan", source:"rule"` |
| LLM server down or timed out, rule exists | `source:"rule"`, `via:"LLM→rule (reason)"` |
| LLM server down or timed out, no rule | `stage:"error", error:"연결 실패..."` |
| Plan parse failed, no rule | `stage:"error", error:"모델 응답 파싱 실패..."` |
| pick service missing | `stage:"error", error:"pick node 없음..."` |
| nav service missing | `stage:"error", error:"nav behavior 없음..."` |
| stop | `vla/stop`, `pick/stop`, `nav/stop` + drive zero |

## 11. LLM gateway (`llm_server.py`)

The Pi does not connect to Ollama on `:11434` directly. It connects to `tools/llm_server.py` on the PC.
The gateway owns the model choice, so the Pi does not need to know the model name. Later, RAG will be added
in `rag_context()` in `llm_server.py` as a system message (for now it is an empty stub).

```text
Pi LlmInput ── /api/chat ──► PC llm_server.py ── /api/chat ──► Ollama :11434
                                   │
                                   └─ rag_context()  (future RAG, no-op for now)
```

```bash
# PC (from the APP folder)
tools/ai-sidecars.sh start
# [ai-sidecars] llm ready (:8767)

# Pi
SRF_DEFAULT_WS_OLLAMA_URL=http://<PC-IP>:8767 ./run-real.sh
# SRF_DEFAULT_WS_OLLAMA_MODEL can be left empty (the gateway picks the model)
```

`ai-sidecars.sh` starts the LLM (8767), VLM (8766), and VLA (8765) together.
Open these ports in the PC firewall (UFW) so the Pi can connect. Example: `sudo ufw allow from <LAN subnet> to any port 8767 proto tcp`.

`llm_server.py` uses `SRF_DEFAULT_WS_LLM_MODEL` (default `gemma3:12b`), and `/api/tags` shows only the gateway model.
The backend Ollama address is `SRF_DEFAULT_WS_OLLAMA_BACKEND` (default `http://127.0.0.1:11434`).
`SRF_DEFAULT_WS_RAG_URL` is for future RAG use.

## 12. Settings

| Variable | Default | Meaning |
|---|---|---|
| `SRF_DEFAULT_WS_OLLAMA_URL` | `http://127.0.0.1:11434` | LLM address. The Pi uses the gateway `http://<PC>:8767` |
| `SRF_DEFAULT_WS_OLLAMA_MODEL` | `gemma3:12b` | Model name on the Pi side. Can be empty when using the gateway |
| `SRF_DEFAULT_WS_LLM_MODE` | `llm` | `llm` · `hybrid` · `rule` (see below) |
| `SRF_DEFAULT_WS_LLM_IMAGE` | `1` | Send the latest color JPEG/PNG with the request |
| `SRF_DEFAULT_WS_LLM_TIMEOUT` | `30` | seconds, minimum 1 |

- Modes:
  - `llm`: stop and arm_preset use rules. Other commands use the LLM first. If the LLM fails, the rules take over.
  - `rule`: a rule match is used. With no match, the LLM is used.
  - `hybrid`: in the current code it runs the same path as `llm`. This is different from the comment in `engine.hpp` (known rule commands win over the rule result).
- Image: attached only when the camera frame is jpeg, jpg, or png. A raw format such as rgb8 sends metadata only.
- The gateway setting (`SRF_DEFAULT_WS_LLM_MODEL`) wins for the model name.

## 13. Tests

```bash
# 90 examples (rules)
./run-tests.sh

# model check alone (PC)
curl -s http://127.0.0.1:11434/api/tags

# web
./run-viz-web.sh        # http://localhost:8080 (default port)
# AI tab → "앞으로 1m", "춤춰", "성공음", "내 몸에 올려놔"
```

`llm/status`, `pick/status`, `vla/status`, and `nav/status` show in the `action` / `plan` lines of the AI panel.

## 14. Robot state context (robot_context)

`AiContextNode` publishes a `robot_context` String (JSON) at 5 Hz (a 0.2 s timer)
([ai_context_node.cpp](../engine/nodes/ai_context/ai_context_node.cpp)). It does not control any hardware.
It only combines the diagnostics from `RobotStatusNode` with the existing sensor and TF topics.

| Field | Content | Source |
|---|---|---|
| `pose`, `velocity` | x, y, yaw in map/odom, linear and angular speed | TF, `odom` |
| `robot.footprint`, `height` | 0.266 x 0.266 m, 0.149 m (including base_scan) | URDF collision box |
| `robot.arm_base`, `arm_reach` | arm base in base_link, reach when fully extended | URDF arm chain |
| `tf.map_base`, `tf.odom_base` | whether the map/odom → base TF is consistent | TF |
| `tf.camera`, `tf.tcp` | live camera and TCP position in base_link | TF |
| `lidar.front/left/right/rear` | nearest distance in 4 directions (m), 0 means nothing seen | `scan` |
| `camera.color/depth`, `depth_min/median` | resolution, age, depth summary of the center area | color/depth topics |
| `arm.joints`, `arm.gripper` | 4 joint angles (rad), gripper (m) | `joint_states` |
| `arm.temperature/current/error` | manipulator motor temperature (°C), current (A), error | `arm_status` |
| `wheels` | wheel position and speed, left/right motor temperature and current | `joint_states`, `diagnostics` |
| `battery` | voltage/%, OpenCR state | `diagnostics` |
| `servers` | LLM/VLM/VLA health (ok, age, details) | HTTP health |

- The LLM call adds `"Robot state JSON: ..."` to the user message. Before acting, the LLM must check
  reachability, obstacles, stale sensors, and whether the gripper holds something. If the action is impossible, it must return `unsupported`.
  The LLM is a **text router**, so camera pixels are not sent. It gets the camera and depth metadata and the latest color image (`SRF_DEFAULT_WS_LLM_IMAGE=1`, default).
  A camera without an image format (such as rgb8) sends metadata only.
- VLM requests send `image_b64` + `question` + `context`. VLA requests send `image_b64` +
  `instruction` + `state` + `context`, so the **real image and state go together**.
- The `ROBOT CONTEXT` row in the web and Qt AI panels (pose, size, lidar, arm, wheels, cam/depth) shows the same snapshot.
