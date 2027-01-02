[English](buzzer.md) · 한국어

# Buzzer: OpenCR 비프와 멜로디

> 버저는 **소리만** 낸다. 제어와 분리되어 있다. LLM 은 `buzzer` intent 와 `melody` 이름만 고른다.
> 멜로디는 `RobotStatusNode` 의 20 ms 타이머가 음을 하나씩 보내고, OpenCR 이 `tone()` 으로 낸다.

## 1. 소스

| 파일 | 역할 |
|---|---|
| [robot_status_node.cpp](../engine/nodes/robot_status/robot_status_node.cpp) | `buzzer`, `buzzer/melody` 서비스, 멜로디 표, 멜로디 타이머 |
| [command_rules.cpp](../engine/nodes/llm_input/command_rules.cpp) | 자연어 키워드 → `buzzer` intent 와 melody |
| [buzzer.hpp](../../../libs/opencr-srf/include/opencr_srf/buzzer.hpp) | `buzzer` 서비스의 요청 · 응답 타입 (`opencr_srf/srv/Buzzer`) |
| [opencr_hardware.cpp](../../../libs/opencr-srf/src/hardware/opencr_hardware.cpp) | `B,<Hz>,<ms>` 전송 |
| [turtlebot_opencr.ino](../firmware/pak/turtlebot_opencr/turtlebot_opencr.ino) | `tone(BDPIN_BUZZER, hz, ms)` |
| [simulated_buzzer.cpp](../../../libs/opencr-srf/simulator/src/simulated_buzzer.cpp) | 시뮬레이터 소리 (Qt `QAudioSink`) |
| [ai.js](../viz/web/www/plugins/ai.js) | AI 패널의 Mario, 성공음 버튼 |

## 2. 서비스

```text
buzzer         : opencr_srf/srv/Buzzer {frequency, duration} → success
buzzer/melody  : String {mario_death|success|party|alarm|beep} → TriggerResponse
```

- `buzzer` 는 단일 톤이다. 보내기 전에 `B,<Hz>,<ms>` 범위를 자른다: 100 ~ 8000 Hz, 10 ~ 2000 ms (`opencr_hardware.cpp`).
- `buzzer/melody` 는 `RobotStatusNode` 가 20 ms 타이머로 음을 순서대로 보낸다.
- 단일 `buzzer` 가 오면 진행 중인 멜로디를 취소한다.
- 모르는 이름이면 `melody: mario_death|success|party|alarm|beep` 라는 메시지로 실패한다.

## 3. 멜로디

`robot_status_node.cpp` 의 `play_melody()` 가 이름을 음 목록으로 바꾼다. `{Hz, ms}` 쌍이다. Hz 가 0 이면 쉼표다.

```cpp
if (name == "mario_death") {
  notes = {
      {1047, 80}, {1047, 80}, {1047, 80}, {0, 320},  {988, 160}, {1397, 160},
      {0, 160},   {1397, 160}, {1397, 240}, {1319, 240}, {1175, 160}, {1047, 160},
      {0, 160},   {659, 160},  {0, 160},   {523, 160},
  };
} else if (name == "success") { notes = {{523, 100}, {659, 100}, {784, 100}, {1047, 200}}; }
else if (name == "party")     { /* 16 음 (코드 주석은 8 초라고 하지만 음 길이 합은 약 2 초) */ }
else if (name == "alarm")     { notes = {{880, 180}, {0, 80}, {880, 180}, {0, 80}, {880, 180}}; }
else if (name == "beep")      { notes = {{2000, 150}}; }
```

- `melody_index_`, `melody_next_`, `melody_active_` 로 진행을 본다. 20 ms 타이머가 본다.
- 각 음 뒤에 `duration + 20 ms` 를 기다린다. OpenCR `tone()` 은 바로 돌아온다.
- `party` 는 자연어 규칙에 없다. 서비스로만 부른다.

## 4. 자연어 명령

자연어는 `command_rules.cpp` 의 키워드로 고른다. 위에서부터 먼저 맞는 규칙이 이긴다.

| melody | 키워드 | 예 |
|---|---|---|
| `mario_death` | 마리오, mario, 게임오버, game over, 또는 "죽" + (소리, 효과음, 음) | 마리오 죽을 때 효과음, 게임오버 소리, mario death |
| `success` | 성공, 딩동, 정답, success, winner, 또는 "축하" + (음, 소리, sound) | 성공음, 딩동댕, 정답 소리, 축하음, success sound |
| `alarm` | 경고, 알람, 알림, 위험, alarm, warning, 삐삐 | 경고음, 위험 알림, alarm, 삐삐 |
| `beep` | 삐, 비프, beep, 삑, 톤 | 삐 소리, 비프음, beep, 짧게 삐 |

### 경계

- `축하해` 는 **춤** (entertainment celebrate) 이다. `축하음` 만 버저 success 다.
- `삐삐` 는 alarm 이다. `삐 소리` 는 beep 이다.
- `마리오`, `게임오버`, "죽" + "소리" 는 mario_death 다.

## 5. 경로

```text
"성공음"
  → command_rules: {intent: "buzzer", melody: "success"}
    → service buzzer/melody
      → RobotStatusNode::play_melody("success")
        → opencr_.buzzer(523, 100) ...
          → 실기: serial "B,523,100" → tone()
          → 시뮬: SimulatedOpenCrHardware → SimulatedBuzzer::play()
```

## 6. 시뮬레이터 소리

`simulator/main.cpp` 가 OpenCR 시뮬레이터의 부저 콜백을 `SimulatedBuzzer::play()` 로 넘긴다.

- `QAudioSink` 와 `ToneStream` (`QIODevice`) 을 쓴다. 44.1 kHz, mono, Int16 이다.
- 사각파 (진폭 0.55) 로 만든다. 피에조 소리에 가깝게 하려는 것이다.
- 엔진 스레드에서 부르면 Qt 메인 스레드로 넘겨 재생한다 (`QueuedConnection`).
- Qt Multimedia 가 없으면 `OPENCR_SRF_SIMULATOR_AUDIO` 가 정의되지 않아 무음 스텁이 된다 ([sim CMakeLists](../../../libs/opencr-srf/simulator/CMakeLists.txt)).
- macOS 에서 `-framework AGL` 링크 오류가 나면 `CMakeLists.txt` 의 `WrapOpenGL` 에서 AGL 항목을 뺀다 (`CMakeLists.txt` 의 `_srf_default_ws_wrap_libs`).

## 7. 디버깅

| 증상 | 확인 |
|---|---|
| 소리가 안 남 | 시스템 볼륨, 오디오 출력 장치, Qt Multimedia 링크 |
| 멜로디가 끊김 | `buzzer` 단일 톤이 멜로디를 취소했는지 |
| 음이 이상함 | OpenCR `B,Hz,ms` 범위 (100 ~ 8000 Hz, 10 ~ 2000 ms) |
| 시뮬만 무음 | `OPENCR_SRF_SIMULATOR_AUDIO` 정의 여부 (Qt Multimedia 필요) |
| 명령이 버저로 안 감 | `command_rules.cpp` 의 키워드 순서 (`축하해` 와 `축하음`) |

## 8. 한계

- 실제 OpenCR 부저는 단일 톤 `tone()` 이다. 멜로디는 SBC 가 음을 시간차로 보내서 만든다.
- 시뮬레이터 소리는 Qt 오디오 장치와 볼륨에 따라 다르다.
- 부저 서비스는 `robot_status` 노드 안에 있지만 이름은 `buzzer` 로 평평하다. 서비스 이름 규칙은 [opencr-srf README](../../../libs/opencr-srf/README.md) 를 본다.
