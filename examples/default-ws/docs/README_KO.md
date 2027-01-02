[English](README.md) · 한국어

# AI 명령 처리 구조 (LLM / VLM / VLA / 매니퓰레이터)

> **한 문장**: LLM은 *무엇을* 할지만 정한다. 모터, 팔, 주행은
> `pick_place`, `nav_behavior`, `vla_node`, `robot_status`가 매번 같은 방식으로 실행한다.
> 기본 `SRF_DEFAULT_WS_LLM_MODE=llm`에서는 LLM이 먼저 의도를 정한다.
> `stop`과 `arm_preset`은 규칙이 먼저 처리하고, LLM이 실패하면 규칙이 대신한다.

## 1. 왜 이렇게 나눴나

| 선택 | 이유 |
|---|---|
| LLM은 라우터만 | 작은 모델은 관절 궤적을 안정적으로 만들지 못한다. 의도와 파라미터만 뽑는다. |
| 규칙 먼저, LLM은 그다음 | 자주 쓰는 명령은 모델 없이 바로 실행된다. |
| 집기와 놓기를 분리 | 집기는 접근과 파지, 놓기는 위치 결정과 놓기다. 실패하는 단계가 다르다. |
| 바닥과 몸은 놓을 곳 | "바닥"과 "내 몸"은 같은 놓기 계획의 목적지가 다를 뿐이다. |
| VLA는 별도 노드 | 학습된 정책은 C++에서 4 Hz로 돌고, 자체 큐와 안전 검사를 가진다. Python은 순전파만 한다. |
| VLM은 질의만 | 이미지 설명을 제어 루프에 넣으면 로봇 동작이 재현되지 않는다. |

## 2. 전체 경로

```mermaid
flowchart LR
  U["브라우저 AI 패널<br/>viz/web/www/plugins/ai.js"] -->|WebRPC llm/command| W["viz-web"]
  W -->|service llm/command| L["llm_input"]
  L -->|키워드 규칙| R["command_rules"]
  L -->|LLM 의도| O["llm_server.py를 거친 Ollama"]
  L -->|drive / turn / dance| B["cmd_vel_nav"]
  L -->|arm_preset| M["MoveGroup move_action"]
  L -->|buzzer| S["RobotStatus buzzer/melody"]
  L -->|pick / place| P["pick_place"]
  P -->|nav2| N["nav2"]
  P -->|MoveIt move_action| M
  L -->|hide / approach| H["nav_behavior"]
  L -->|vlm/query| V["vlm"]
  L -->|vla/command| A["vla"]
  A -->|4 Hz 팔 명령| B
```

| 계층 | 위치 | 역할 |
|---|---|---|
| 프레임워크 | [srf-engine](../../../libs/srf-engine/README.md) | Node, 서비스, 토픽, 액션, TF |
| 로봇 앱 | `engine/` | 하드웨어와 AI, 명령 노드를 조립 |
| 시뮬레이터 | `simulator/`와 [srf-simulator](../../../libs/srf-simulator/README.md) | 로봇, 월드, 센서, Qt 화면 |
| 웹 | `viz/web/` | WebSocket RPC와 AI 패널 |
| 모델 sidecar | `tools/` | PyTorch와 Transformers를 HTTP 서버로 감싼 것 |

## 3. 명령

예시는 네 묶음이다. 전체 목록은 [commands_KO.md](commands_KO.md)에 있다.

| 묶음 | 예시 | 계획 |
|---|---|---|
| [매니퓰레이터 (20)](commands_KO.md#1-매니퓰레이터-20) | "앞에 있는 노란색 퍽을 집어 올려" · "내 몸에 올려놔" · "팔 접어" | `pick target=yellow` · `place target=body` · `arm_preset stow` |
| [주행 (20)](commands_KO.md#2-주행-20) | "앞으로 1m" · "왼쪽으로 90도" · "멈춰" | `drive forward 1.0m` · `drive left 90°` · `stop` |
| [엔터테인먼트 (30)](commands_KO.md#3-엔터테인먼트-30) | "춤춰" · "빙글빙글 돌아" · "인사해" · "손 흔들어" | `dance style=dance` 등 |
| [비프음 (20)](commands_KO.md#4-비프음-20) | "마리오 죽을 때 효과음" · "성공음" · "삐 소리" | `buzzer mario_death` 등 |

## 4. LLM 의도 → 도구

| 의도 | 파라미터 | 처리 | 서비스 또는 토픽 |
|---|---|---|---|
| `drive` | `meters`, `direction` | `start_drive` / `start_turn` | `cmd_vel_nav` |
| `dance` | `style` | 100 ms 패턴 (일부는 팔 명령도 쓴다) | `cmd_vel_nav`, `arm_joint_command` |
| `arm_preset` | `preset` (home 또는 stow) | MoveGroup 프리셋 | `move_action` |
| `buzzer` | `melody` | 멜로디 시퀀서 | `buzzer/melody` |
| `pick` | `target` (색) | 접근 후 MoveIt 집기 | `pick/command` |
| `place` | `target` (floor 또는 body) | 놓기 | `pick/command` |
| `hide` | 없음 | 벽 뒤 빈 칸으로 nav2 이동 | `nav/hide` |
| `approach` | 없음 | 라이다로 벽 앞 0.28 m에 멈춘다 | `nav/approach` |
| `vlm_query` | `question` | 이미지 질의응답 | `vlm/query` |
| `vla_pick` | `target` | 학습된 정책, 4 Hz 청크 | `vla/command` |
| `stop` | 없음 | 주행, 팔, nav, VLA 정지 | `vla/stop`, `pick/stop`, `nav/stop` |
| `unsupported` | 없음 | 거부 | 없음 |

`llm/status`의 `source`가 `rule` 또는 `llm`을 알려준다. 어느 경로로 실행됐는지 볼 수 있다.

## 5. 서비스 이름

SRF는 서비스 이름에 네임스페이스를 자동으로 붙이지 않는다. 준 이름이 그대로 등록된다.

| 종류 | 예 |
|---|---|
| 서브시스템 API | `llm/command`, `pick/command`, `nav/hide`, `vla/command`, `vlm/query` |
| 노드 내부 | `move_group/scrub` |
| 이전 방식의 평평한 이름 | `buzzer`, `buzzer/melody`, `arm/stop` (`robot_status` 안) |

## 6. 팔이 물건을 집는 순서

1. `pick`이 `pick/command`로 가고, `pick_place` 워커가 받는다.
2. 물체가 0.80 m보다 멀면 nav2가 그 앞의 대기 위치까지 간다.
3. 0.80 m 안이면 로봇이 짧게 다가간다.
4. MoveIt이 관절 공간 단계를 실행한다 (`move_action`): 접근, 내려가기, 닫기, 들기.
5. 결과의 `error_code`를 확인한다. 오류면 `pick/status`로 알린다.

자세한 것은 [manipulator_KO.md](manipulator_KO.md)에 있다.

## 7. 문서 목록

- [commands_KO.md](commands_KO.md): 네 묶음의 예시 명령
- [llm_KO.md](llm_KO.md): 키워드 규칙, Ollama 스키마, 워커와 상태, 라우팅
- [vlm_KO.md](vlm_KO.md): `vlm_node`와 SmolVLM2 sidecar, 이미지 질의응답
- [vla_KO.md](vla_KO.md): `vla_node` 4 Hz, waffle-color sidecar
- [manipulator_KO.md](manipulator_KO.md): 집기와 놓기, nav2 접근, MoveIt, 시뮬레이터 잡기
- [nav_KO.md](nav_KO.md): 주행과 회전, 벽 접근, 숨기
- [buzzer_KO.md](buzzer_KO.md): OpenCR `B,Hz,ms`, 멜로디, 시뮬레이터 소리
- [simulator_KO.md](simulator_KO.md): 물체 끌기, 높이, D435 카메라
- [onnxruntime_KO.md](onnxruntime_KO.md): ONNX Runtime으로 하는 RL 주행

## 8. 실행

```bash
./run-simulator-vizweb.sh                 # 시뮬레이터 :9000, 웹 뷰어 :8080
./tools/ai-sidecars.sh start              # VLA :8765, VLM :8766, LLM 게이트웨이 :8767
./tools/ai-sidecars.sh status
./tools/ai-sidecars.sh stop
```

`default-ws` 폴더에서 실행한다. sidecar는 기본으로 `0.0.0.0`에 붙으므로 로봇이 접속할 수 있다.
모델 파일은 이 체크아웃에 없다. 코드가 어디서 읽는지는 [vla_KO.md](vla_KO.md)와 [vlm_KO.md](vlm_KO.md)를 본다.

## 9. 시험

```bash
./run-tests.sh
```

명령 예시는 `tests/test_commands.cpp`에서 확인한다.

## 10. 현재 한계

- 12 cm 대형 퍽은 4 cm 그리퍼로 못 잡는다. 시험용으로 4 cm × 12 cm 노란 퍽을 추가했다.
- 실기 집기는 D435 검출로 그리퍼 폭을 맞춘다. 물체가 최대 개방 폭(약 6.2 cm)보다 크면 거부한다. 검출은 red, yellow, blue만 지원한다.
- 시뮬레이터 잡기는 kinematic attach다. 실제 마찰이나 미끄러짐은 없다.
- `hide`와 nav2 접근은 지도와 localization이 필요하다. 지도가 실제 월드와 다르면 nav2가 재계획만 반복하다 90초 뒤 실패할 수 있다.
- VLA 모델 `waffle-color-73`은 red와 blue만 다룬다. Isaac 로봇의 카메라 뷰로 학습했으므로 시뮬레이터 D435에서는 계획이 이상할 수 있다. 노란 퍽은 `pick`을 쓴다.
- VLA sidecar는 500M 모델을 CPU나 MPS에서 돌린다. 10 Hz 실시간은 아니다. 청크 큐가 주기를 지킨다.
- `dance`는 2~8초 동안 명령 큐를 점유한다. `stop`으로 즉시 취소한다.
