English · [한국어](commands_KO.md)

# 90 natural-language command examples

> This doc lists 90 command examples: manipulator 20 + driving 20 + entertainment 30 + buzzer 20.
> The same 90 are in the test file [tests/test_commands.cpp](../tests/test_commands.cpp).
> The `plan` column has the same shape as the `plan` line in the AI panel and the `plan` JSON in `llm/status`.

## 0. How to read it

With the default mode (`SRF_DEFAULT_WS_LLM_MODE=llm`), a command goes like this:

```text
"앞으로 1m"  ("1 m forward")
  → llm_input::handle_command (queues it and returns a request_id)
  → worker: process()
    → stop and arm_preset are handled by rules at once
    → everything else: the LLM (Ollama /api/chat) picks the intent
      → {"intent":"drive","direction":"forward","meters":1.0}
    → if the LLM fails or returns unsupported, the rules (command_rules.cpp) are the fallback
    → dispatch
      → cmd_vel_nav at 0.15 m/s forward
      → stop at 1 m, llm/status done
```

- **stop and arm_preset use rules first**: commands like "멈춰" and "팔 접어" do not go to the LLM.
- **LLM first, rules as fallback**: the other commands are read by the LLM first. If the LLM server is down or its answer is wrong, the rules take over.
- **Rules only**: with `SRF_DEFAULT_WS_LLM_MODE=rule`, a sentence that matches a rule runs without the LLM. Only sentences with no rule go to the LLM.
- `meters` is 0 when the intent is not drive. `degrees` is 0 when it is not a turn.
- `place` takes `target` = `floor` or `body` (the robot's own deck).
- `pick` only targets the **yellow puck** for now. Red and blue go to `vla_pick` (the learned policy).

---

## 1. Manipulator (20)

| # | Command (Korean) | plan | What happens |
|---:|---|---|---|
| 1 | 앞에 있는 노란색 퍽을 집어 올려 | `pick target=yellow` | nav2 approach → MoveIt approach/descend/close/lift |
| 2 | 노란 퍽 집어 | `pick target=yellow` | same as above |
| 3 | 퍽을 들어 올려 | `pick target=yellow` | same as above |
| 4 | 물건 집어 | `pick target=yellow` | same as above (default color yellow) |
| 5 | 그리퍼로 잡아 | `pick target=yellow` | same as above |
| 6 | 앞의 노란 공 잡아 | `pick target=yellow` | same as above |
| 7 | pick up the yellow puck | `pick target=yellow` | same as above |
| 8 | grab the puck | `pick target=yellow` | same as above |
| 9 | 노란색 원기둥 집어 | `pick target=yellow` | same as above |
| 10 | 퍽 들어 | `pick target=yellow` | same as above |
| 11 | 바닥에 내려놔 | `place target=floor` | lower z=0.06 → open → retreat |
| 12 | 내려놔 | `place target=floor` | same as above |
| 13 | 다시 내려놔 | `place target=floor` | same as above |
| 14 | place on floor | `place target=floor` | same as above |
| 15 | put it down | `place target=floor` | same as above |
| 16 | 내 몸에 올려놔 | `place target=body` | free spot from `sim/deck_free` → put on the deck |
| 17 | 잡은 물건을 내 몸에 올려놔 | `place target=body` | same as above |
| 18 | 상판에 올려놔 | `place target=body` | same as above |
| 19 | 팔 홈으로 | `arm_preset preset=home` | MoveIt home pose |
| 20 | 팔 접어 | `arm_preset preset=stow` | MoveIt stow pose |

### Why pick and place are separate plans

- `pick` **finds an object, approaches it, and grabs it**. nav2 approach, 4 MoveIt steps, gripper close.
- `place` **sets down an object already held**. Only the drop position differs.
- Floor and body are the **target parameter** of place, not separate intents.
  - `내려놔` → `target=floor`
  - `내 몸에 올려놔` → `target=body`

### Free spot for body place

`pick_place` calls the `sim/deck_free` service. The simulator gives an `(x, y)` that avoids the LDS, the arm base, and any payload already on the deck
(`simulator/main.cpp`, `engine/nodes/pick_place/pick_place_node.cpp`).
If the service is missing, it falls back to `(0.05, 0)`.

---

## 2. Driving (20)

| # | Command (Korean) | plan | What happens |
|---:|---|---|---|
| 1 | 앞으로 1m | `drive forward 1.0m` | forward 1 m at 0.15 m/s |
| 2 | 전진 1미터 | `drive forward 1.0m` | same as above |
| 3 | 앞으로 가 | `drive forward 0.5m` | no number → 0.5 m |
| 4 | 직진 | `drive forward 0.5m` | same as above |
| 5 | 1m 앞으로 | `drive forward 1.0m` | same as above |
| 6 | go forward 1 meter | `drive forward 1.0m` | same as above |
| 7 | move forward 50cm | `drive forward 0.5m` | cm → m |
| 8 | 앞으로 0.5m 이동 | `drive forward 0.5m` | same as above |
| 9 | 전진해 | `drive forward 0.5m` | same as above |
| 10 | 뒤로 0.5m | `drive backward 0.5m` | backward |
| 11 | 후진 | `drive backward 0.5m` | backward |
| 12 | 뒤로 가 | `drive backward 0.5m` | backward |
| 13 | back up 30cm | `drive backward 0.3m` | backward |
| 14 | 왼쪽으로 90도 | `drive left 90°` | turn left in place |
| 15 | 좌회전 | `drive left 90°` | no angle → 90° |
| 16 | 오른쪽으로 45도 | `drive right 45°` | turn right in place |
| 17 | 우회전 | `drive right 90°` | same as above |
| 18 | turn left 90 | `drive left 90°` | same as above |
| 19 | turn right | `drive right 90°` | same as above |
| 20 | 멈춰 | `stop` | drive/arm/nav/VLA stop at once |

### Driving safety chain

```text
cmd_vel_nav → twist_mux (navigation.priority 10) → velocity_smoother → collision_monitor → cmd_vel
```

- `drive` stops on **odom distance**. It uses odom, not the lidar.
- If the robot moves less than 1 cm in 2 seconds, it stops with `drive stalled (collision?)`.
- collision_monitor can stop the robot first. So "the command succeeded but it stopped early" can be normal.

### Wall and hide (driving behaviors)

| Example command | plan | What happens |
|---|---|---|
| 앞에 보이는 벽까지 가까이 붙어 | `approach` | scan the front ±0.35 rad, drive forward to 0.28 m |
| 안 보이는 곳으로 숨어 | `hide` | a hidden free cell in the global costmap → nav2 |

`approach` works without a map. `hide` needs **a map + localization**.
See [nav.md](nav.md) for details.

---

## 3. Entertainment (30)

| # | Command (Korean) | plan | What happens |
|---:|---|---|---|
| 1 | 춤춰 | `dance style=dance` | 4 s forward/back + turn left/right |
| 2 | 춤춰봐 | `dance style=dance` | same as above |
| 3 | 댄스 | `dance style=dance` | same as above |
| 4 | dance | `dance style=dance` | same as above |
| 5 | 춤 한번 춰 | `dance style=dance` | same as above |
| 6 | 신나게 춤춰 | `dance style=dance` | same as above |
| 7 | 파티 타임 | `dance style=show` | 8 s show (drive + arm wave + party melody) |
| 8 | celebrate | `dance style=celebrate` | success melody + 3 s dance |
| 9 | 축하해 | `dance style=celebrate` | same as above |
| 10 | 기뻐 | `dance style=dance` | 4 s dance |
| 11 | 빙글빙글 돌아 | `dance style=spin` | 3 s spin in place |
| 12 | 한 바퀴 돌아 | `dance style=spin` | same as above |
| 13 | 제자리에서 돌아 | `dance style=spin` | same as above |
| 14 | spin | `dance style=spin` | same as above |
| 15 | 흔들어 | `dance style=wiggle` | 3 s side-to-side |
| 16 | 몸을 흔들어 | `dance style=wiggle` | same as above |
| 17 | 좌우로 흔들어 | `dance style=wiggle` | same as above |
| 18 | wiggle | `dance style=wiggle` | same as above |
| 19 | 인사해 | `dance style=bow` | 2 s bow forward and back |
| 20 | 고개 숙여 | `dance style=bow` | same as above |
| 21 | 노래부르면서 춤춰 | `dance style=show` | 8 s drive dance + arm wave + party melody |
| 22 | 음악 틀고 춤춰 | `dance style=show` | same as above |
| 23 | 노래하면서 춤춰 | `dance style=show` | same as above |
| 24 | 음악과 함께 춤춰 | `dance style=show` | same as above |
| 25 | 파티해 | `dance style=show` | same as above |
| 26 | 쇼 해봐 | `dance style=show` | same as above |
| 27 | 웨이브해 | `dance style=wave` | 3 s arm wave in place |
| 28 | 팔 흔들어 | `dance style=wave` | same as above |
| 29 | 손 흔들어 | `dance style=wave` | same as above |
| 30 | 신나게 놀아봐 | `dance style=show` | 8 s show |

### How dance moves

The `llm_input` worker publishes `cmd_vel_nav` every 100 ms. The worker is busy during a dance, so the next command waits until the dance ends.
`정지` / `stop` sets `dance_cancel_` and stops at once with zero speed.

```cpp
// idea (llm_input_node.cpp: dance())
while (!cancel && elapsed < duration) {
  publish("cmd_vel_nav", pattern(style, elapsed));
  sleep(100ms);
}
publish("cmd_vel_nav", zero);
```

- `dance`: `linear=0.07*sin(3t)`, `angular=0.7*sin(6t)`
- `spin`: `angular=0.9`
- `wiggle`: `angular=±0.8` (every 0.4 s)
- `bow`: `linear=±0.07` (every 0.4 s)
- `celebrate`: `success` melody, then a 3 s dance
- `show`: 8 s. `linear=0.08*sin(0.8t)`, `angular=0.6*sin(1.3t)` +
  `party` melody + 5-joint wave
- `wave`: 3 s. Base stopped + 5-joint wave

`show` and `wave` send `arm_joint_command_mission` at 5 Hz. `joint_state_mux` lets it win over MoveIt (50 over 10) until 0.5 s after the last one. `정지` stops the base and arm at once through `dance_cancel_`.

---

## 4. Buzzer (20)

| # | Command (Korean) | plan | Melody |
|---:|---|---|---|
| 1 | 마리오 죽을 때 효과음 | `buzzer mario_death` | Mario death, 16 notes |
| 2 | 마리오 죽는 소리 | `buzzer mario_death` | same as above |
| 3 | 게임오버 소리 | `buzzer mario_death` | same as above |
| 4 | mario death | `buzzer mario_death` | same as above |
| 5 | 죽을 때 효과음 | `buzzer mario_death` | same as above |
| 6 | 성공음 | `buzzer success` | rising do-mi-sol-do, 4 notes |
| 7 | 성공 소리 | `buzzer success` | same as above |
| 8 | 딩동댕 | `buzzer success` | same as above |
| 9 | 축하음 | `buzzer success` | same as above |
| 10 | success sound | `buzzer success` | same as above |
| 11 | 정답 소리 | `buzzer success` | same as above |
| 12 | 경고음 | `buzzer alarm` | 880 Hz warning, 3 times |
| 13 | 경고 알람 | `buzzer alarm` | same as above |
| 14 | 위험 알림 | `buzzer alarm` | same as above |
| 15 | alarm | `buzzer alarm` | same as above |
| 16 | 삐삐 | `buzzer alarm` | same as above |
| 17 | 삐 소리 | `buzzer beep` | 2000 Hz, 150 ms |
| 18 | 비프음 | `buzzer beep` | same as above |
| 19 | beep | `buzzer beep` | same as above |
| 20 | 짧게 삐 | `buzzer beep` | same as above |

### Buzzer path

```text
llm_input::play_melody(name)
  → service buzzer/melody {name}
    → RobotStatus: plays the notes in order on a 20 ms timer
      → OpenCR serial "B,<Hz>,<ms>"  (libs/opencr-srf/src/hardware/opencr_hardware.cpp)
        → real robot: tone(BDPIN_BUZZER, Hz, ms)  (firmware turtlebot_opencr.ino)
        → simulator: Qt QAudioSink square wave
```

- There is also a single-tone service `buzzer {frequency, duration}`.
- If `buzzer/melody` is playing, a single `buzzer` call cancels the melody.
- For note and volume problems, see [buzzer.md](buzzer.md).

---

## 5. Rule matching order (important)

`parse_command()` in `command_rules.cpp` checks in this order. If the order changes,
"내 몸에 올려놔" can leak into pick, and "팔 숨겨" into hide.

```text
1. stop          (멈춰/정지/스톱/그만/stop/halt)
2. arm_preset    (only with an arm word: 팔/arm/그리퍼; 접/숨/stow → stow, 홈/home/펴/올려 → home)
3. place body    (몸/상판/덱/deck/body + 놓/내려/올려)
4. place floor   (바닥/floor/내려놔/put down/down)
5. pick          (집/잡/픽/pick/grab/lift, or 퍽/물건/공 + 들어)
6. hide          (숨/안 보이/가려/hide/cover/behind)
7. approach      (벽/wall/붙어/approach/가까이)
8. buzzer        (마리오/성공/경고/삐)
9. dance         (쇼/웨이브/춤/빙글/흔들/인사/축하)
10. drive        (direction + number)
```

### Edge cases

| Sentence | Why it is read this way |
|---|---|
| `축하해` | dance celebrate (`축하음` is buzzer success) |
| `축하음` | buzzer success (it has `음`) |
| `삐삐` | buzzer alarm (`삐 소리` is beep) |
| `팔 숨겨` | arm_preset stow (`숨어` is hide) |
| `몸을 흔들어` | dance wiggle (place body needs `놓/올려`) |
| `빙글빙글 돌아` | dance spin (checked before drive turn) |
| `안 보이는 곳으로 숨어` | hide (`보이` alone must not make it approach) |
| `앞에 보이는 벽까지` | approach (the wall wins even though `앞` is there) |

---

## 6. What if no rule matches?

A sentence with no rule goes to the LLM. If the LLM returns `unsupported` and there is no rule,
the result is `unsupported`. If the LLM server is down and there is no rule, the result is `error`.

```text
"책상 위에 있는 빨간 큐브를 왼쪽으로 옮겨줘"  ("move the red cube on the desk to the left")
  → no rule
  → Ollama → JSON plan
  → llm/status {source:"llm", plan:{...}}
```

If Ollama returns a bad plan, `apply_direction_hint()` fixes left/right/back/turn words into a drive plan, in a fixed way.
If it is still unclear, the result is `unsupported`.

---

## 7. Tests

The 90 examples are checked by unit tests ([test_commands.cpp](../tests/test_commands.cpp)).
The test names are `commands_manipulator_20`, `commands_driving_20`,
`commands_entertainment_30`, and `commands_beep_20`.

```bash
./build.sh tests     # build (macOS uses build-mac/)
./run-tests.sh       # run the tests
```

On the real simulator, type the same sentences into the web AI panel and check the
`source` field in `llm/status`. `stop` and `arm_preset` are always `rule`.
The other commands are `llm` when the LLM answers, and `rule` when the LLM fails.
