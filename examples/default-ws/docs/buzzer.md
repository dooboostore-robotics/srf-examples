English · [한국어](buzzer_KO.md)

# Buzzer: OpenCR beep and melody

> The buzzer only **makes sound**. It is separate from control. The LLM picks only a `buzzer` intent and a `melody` name.
> A melody is played by a 20 ms timer in `RobotStatusNode`. It sends one note at a time to OpenCR, which plays it with `tone()`.

## 1. Sources

| File | Role |
|---|---|
| [robot_status_node.cpp](../engine/nodes/robot_status/robot_status_node.cpp) | `buzzer` and `buzzer/melody` services, melody table, melody timer |
| [command_rules.cpp](../engine/nodes/llm_input/command_rules.cpp) | Natural-language keywords → `buzzer` intent and melody |
| [buzzer.hpp](../../../libs/opencr-srf/include/opencr_srf/buzzer.hpp) | Request and response types of the `buzzer` service (`opencr_srf/srv/Buzzer`) |
| [opencr_hardware.cpp](../../../libs/opencr-srf/src/hardware/opencr_hardware.cpp) | Sends `B,<Hz>,<ms>` |
| [turtlebot_opencr.ino](../firmware/pak/turtlebot_opencr/turtlebot_opencr.ino) | `tone(BDPIN_BUZZER, hz, ms)` |
| [simulated_buzzer.cpp](../../../libs/opencr-srf/simulator/src/simulated_buzzer.cpp) | Simulator sound (Qt `QAudioSink`) |
| [ai.js](../viz/web/www/plugins/ai.js) | Mario and success-sound buttons in the AI panel |

## 2. Services

```text
buzzer         : opencr_srf/srv/Buzzer {frequency, duration} → success
buzzer/melody  : String {mario_death|success|party|alarm|beep} → TriggerResponse
```

- `buzzer` is a single tone. Before sending, the values are clamped to `B,<Hz>,<ms>` range: 100 – 8000 Hz and 10 – 2000 ms (`opencr_hardware.cpp`).
- `buzzer/melody` makes `RobotStatusNode` send the notes one by one from a 20 ms timer.
- A single `buzzer` call cancels the melody that is playing.
- An unknown name fails with the message `melody: mario_death|success|party|alarm|beep`.

## 3. Melodies

`play_melody()` in `robot_status_node.cpp` turns a name into a list of notes. Each note is `{Hz, ms}`. A Hz of 0 is a rest.

```cpp
if (name == "mario_death") {
  notes = {
      {1047, 80}, {1047, 80}, {1047, 80}, {0, 320},  {988, 160}, {1397, 160},
      {0, 160},   {1397, 160}, {1397, 240}, {1319, 240}, {1175, 160}, {1047, 160},
      {0, 160},   {659, 160},  {0, 160},   {523, 160},
  };
} else if (name == "success") { notes = {{523, 100}, {659, 100}, {784, 100}, {1047, 200}}; }
else if (name == "party")     { /* 16 notes (the code comment says 8 s, but the notes add up to about 2 s) */ }
else if (name == "alarm")     { notes = {{880, 180}, {0, 80}, {880, 180}, {0, 80}, {880, 180}}; }
else if (name == "beep")      { notes = {{2000, 150}}; }
```

- `melody_index_`, `melody_next_` and `melody_active_` track progress. The 20 ms timer checks them.
- After each note, it waits `duration + 20 ms`. OpenCR `tone()` returns at once.
- `party` is not in the natural-language rules. It can only be called through the service.

## 4. Natural-language commands

Natural language is matched by keywords in `command_rules.cpp`. The first rule that matches wins, in the order below.

| melody | Keywords | Examples |
|---|---|---|
| `mario_death` | 마리오, mario, 게임오버, game over, or "죽" + (소리, 효과음, 음) | 마리오 죽을 때 효과음, 게임오버 소리, mario death |
| `success` | 성공, 딩동, 정답, success, winner, or "축하" + (음, 소리, sound) | 성공음, 딩동댕, 정답 소리, 축하음, success sound |
| `alarm` | 경고, 알람, 알림, 위험, alarm, warning, 삐삐 | 경고음, 위험 알림, alarm, 삐삐 |
| `beep` | 삐, 비프, beep, 삑, 톤 | 삐 소리, 비프음, beep, 짧게 삐 |

(The keywords are in Korean as the user speaks them.)

### Edge cases

- `축하해` is a **dance** (entertainment celebrate). Only `축하음` is the buzzer success sound.
- `삐삐` is alarm. `삐 소리` is beep.
- `마리오`, `게임오버`, and "죽" + "소리" are mario_death.

## 5. Path

```text
"성공음"
  → command_rules: {intent: "buzzer", melody: "success"}
    → service buzzer/melody
      → RobotStatusNode::play_melody("success")
        → opencr_.buzzer(523, 100) ...
          → robot: serial "B,523,100" → tone()
          → simulator: SimulatedOpenCrHardware → SimulatedBuzzer::play()
```

## 6. Simulator sound

`simulator/main.cpp` passes the simulated OpenCR buzzer callback to `SimulatedBuzzer::play()`.

- It uses `QAudioSink` and `ToneStream` (a `QIODevice`). The format is 44.1 kHz, mono, Int16.
- It makes a square wave (amplitude 0.55), to sound closer to a piezo buzzer.
- A call from the engine thread is passed to the Qt main thread to play (`QueuedConnection`).
- Without Qt Multimedia, `OPENCR_SRF_SIMULATOR_AUDIO` is not defined and the sound is a silent stub ([sim CMakeLists](../../../libs/opencr-srf/simulator/CMakeLists.txt)).
- If macOS linking fails with `-framework AGL`, remove the AGL entry from `WrapOpenGL` in `CMakeLists.txt` (`_srf_default_ws_wrap_libs`).

## 7. Debugging

| Symptom | Check |
|---|---|
| No sound | System volume, audio output device, Qt Multimedia link |
| Melody stops early | Did a single `buzzer` call cancel the melody? |
| Wrong pitch or length | OpenCR `B,Hz,ms` range (100 – 8000 Hz, 10 – 2000 ms) |
| Simulator only is silent | Is `OPENCR_SRF_SIMULATOR_AUDIO` defined? (needs Qt Multimedia) |
| Command does not reach the buzzer | Keyword order in `command_rules.cpp` (`축하해` vs `축하음`) |

## 8. Limits

- A real OpenCR buzzer plays one tone with `tone()`. A melody is made by the SBC sending the notes one after another with delays.
- The simulator sound depends on the Qt audio device and volume.
- The buzzer service runs inside the `robot_status` node, but its name is the flat `buzzer`. For service naming rules, see the [opencr-srf README](../../../libs/opencr-srf/README.md).
