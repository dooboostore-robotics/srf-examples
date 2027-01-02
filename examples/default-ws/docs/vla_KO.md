[English](vla.md) · 한국어

# VLA: 빨강/파랑 큐브 정책, 4 Hz 행동 청크

> VLA 는 **학습된 행동 정책**이다. LLM 처럼 계획 텍스트를 만들지 않는다.
> `vla_node` (C++) 가 4 Hz 주기, 큐, 안전을 맡는다. Python sidecar 는 모델 `forward` 만 한다.

## 1. 소스

| 파일 | 역할 |
|---|---|
| `engine/nodes/vla/vla_node.cpp` | 관측 모으기, `/plan` 호출, 4 Hz 큐, 안전, 상태 |
| `engine/nodes/llm_input/llm_input_node.cpp` | `vla_pick` → `vla/command` |
| `tools/vla_server.py` | waffle-color 정책 HTTP sidecar (`/plan`) |
| `tools/learning/color_imitation.py` | `ColorPolicy`: 색 블록 위치 + 학습된 가중치 |
| `tools/learning/policy.py` | 상위 VLA 인코더 (`Policy`) |
| `tools/ai-sidecars.sh` | PC 에서 sidecar 시작/정지 |

모델 파일은 `artifacts/models/vla/` 에서 읽는다 (`vla_server.py` 기본값). 이 트리에는 모델 파일이 없다.

## 2. 경로

```text
LLM intent=vla_pick target="red block"
  → vla/command (String)
    → vla_node worker
      관측:
        camera/color/image_raw  (최신 프레임, base64)
        joint_states            (joint1..joint4, gripper_left_joint)
        odom                    (linear.x, angular.z)
        robot_context           (문자열, 그대로 전달)
        state = [v, w, j1, j2, j3, j4, gripper]   (7)
      → POST http://127.0.0.1:8765/plan
          {image_b64, encoding, width, height, instruction, state, context}
            → ColorPolicy.plan()
              → 92 x 7 행동 (베이스 v/w + 관절 4 + 그리퍼)
      → actions_flat 을 7개씩 잘라 Action 으로 만든다
      → 4 Hz timer: 큐에서 하나씩 꺼내
        cmd_vel_nav        (v, w)
        arm_joint_command  (JointState, 5 관절)
      → vla/status (String JSON)
```

`instruction` 은 색으로 정한다. `red`/`빨` → 빨강 문장, `blue`/`파` → 파랑 문장. 그 밖이면 target 을 그대로 쓴다. sidecar 는 빨강/파랑이 아니면 400 을 낸다.

## 3. 주기와 큐 (중요)

- **주기는 `vla_node` 의 timer 가 지킨다.** 기본 0.25 s (4 Hz).
- 모델 추론은 워커 스레드에서 한다. 한 번에 92 스텝 (23 s) 청크를 받는다.
- `SRF_DEFAULT_WS_VLA_REPLAN_STEPS` (기본 8) 스텝마다 큐를 비우고, 최신 카메라/관절/odom 으로 다시 계획한다.
  0 이면 한 청크를 끝까지 열린 루프로 실행한다.
  재계획 중에는 베이스를 멈춘다. 팔은 마지막 명령을 유지한다.
- 추론이 느려도 제어 루프는 모델을 기다리지 않는다. 큐가 비어 있으면 아무 명령도 내지 않는다.
- 청크가 끝나면 베이스를 멈추고 팔 제어를 `joint_trajectory_controller` 로 돌려준다.
- OpenCR/모터 서보 루프는 더 빠르고 (100 Hz), 4 Hz 상위 목표를 보간하거나 유지한다. (이 값은 코드에서 확인하지 않았다.)

## 4. 안전

- 관절 리밋 (`vla_node.cpp` 의 `kJointLimits`, `actions.py` 와 같은 값): j1 ±2.827, j2 [-1.791, 1.571], j3 [-0.942, 1.382], j4 [-1.791, 2.042], gripper [-0.010, 0.019]. 명령 전에 자른다.
- base: `|v| ≤ 0.26`, `|w| ≤ 1.82`. 명령 전에 자른다.
- 팔에는 `arm_joint_command_mission` 을 보낸다. `joint_state_mux` 에서 MoveIt 을 이기고 (50 대 10), 화면의 슬라이더 (100) 에는 진다.
- `vla/stop` 서비스: 큐를 비우고 base 를 0 으로 한다. 팔은 마지막 명령 뒤 0.5 초에 놓인다. MoveIt 이나 nav 목표는 건드리지 않는다.
- sidecar 응답이 `timeout_s` (기본 180 s) 를 넘으면 `error`. 응답에 `actions_flat` 이 없거나 7 의 배수가 아니어도 `error`.

## 5. 모델

`context` 에는 `robot_context` JSON 이 문자열로 들어 있다 (TF, URDF 크기, 라이다, 카메라, 팔, 바퀴, 배터리). **지금 sidecar (`vla_server.py`) 는 `context` 를 읽지 않는다.** 입력은 이미지, 지시문, `state` 뿐이다.

```text
waffle-color-73.npz  (색 궤적 head)
  parent: waffle-hf-vla.pt
  backbone: SmolVLM2-500M-Video-Instruct (4cde9d2...)
  input: 시작 RGB + 영어 지시 ("Pick up the red/blue cube...") + state 7
  output: 92 x 7 (4 Hz)
```

- **빨강/파랑 전용**이다. 노란 퍽은 `pick` (결정적 MoveIt) 으로 간다.
- `color_imitation.py` 의 `image_features()` 는 지시문의 색으로 이미지에서 블록을 찾는다. 블록 픽셀이 50 개 미만이면 `ValueError` 이고 sidecar 는 HTTP 400 을 낸다.
- `parent_sha256` 이 맞지 않으면 모델 로드가 실패한다 (`color_imitation.py`).
- 학습은 Isaac Sim 의 로봇 전방 D435 뷰로 했다. SRF 시뮬 D435 와 조명과 기하가 달라서 계획이 틀릴 수 있다. 성공을 보장하지 않는다.
- CPU/MPS 에서 500M 추론은 실시간 10 Hz 가 아니다. 청크 큐로 주기를 지킨다.

## 6. sidecar 실행

로봇 (Pi) 에는 torch/transformers 가 없다. **PC 에서 sidecar 를 띄우고 로봇이 PC 의 LAN IP 로 접속한다.** Pi 와 PC 가 나뉘어 있으면 반드시 `--host 0.0.0.0` 을 쓴다.

```bash
# PC 에서 LLM/VLM/VLA sidecar 를 한꺼번에 (처음에는 venv 를 만든다)
tools/ai-sidecars.sh start
tools/ai-sidecars.sh status

# 하나만 직접 실행 (APP 기준 경로)
tools/vla-venv/bin/python tools/vla_server.py --host 0.0.0.0 --threads 8
# [vla_server] ready http://0.0.0.0:8765/plan
```

- `ai-sidecars.sh` 는 venv 가 없으면 만들고 `transformers==5.10.4` 와 `num2words` 를 설치한다. torch 와 torchvision 은 설치하지 않는다. 이미 있어야 한다.
- `vla_server.py` 는 `--learning-dir` (기본 `tools/learning`), `--parent`, `--color` 경로가 없으면 시작하지 않는다.
- 모델 캐시 (`HF_HOME`): `artifacts/models/vla/hf-cache`. `ai-sidecars.sh` 는 이 자리가 없고 `~/.cache/huggingface` 가 있으면 링크를 만든다.

로봇 쪽:

```bash
SRF_DEFAULT_WS_VLA_URL=http://10.2.150.129:8765/plan ./build/srf_default_ws_real
```

기본값은 `http://127.0.0.1:8765/plan` 이다 (`engine/engine.hpp`).

PC 방화벽 (UFW) 이 켜져 있으면 8765 를 연다.

```bash
sudo ufw allow from 10.2.150.0/23 to any port 8765 proto tcp
```

결정적 `pick`/`place` 는 VLA 없이 돈다.

모델과 캐시 위치:

```text
artifacts/models/vla/waffle-hf-vla.pt
artifacts/models/vla/waffle-color-73.npz
artifacts/models/vla/hf-cache/   # SmolVLM2 weights (HF_HOME)
```

## 7. 요청과 응답 예시

요청:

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

응답:

```json
{"ok":true,"instruction":"Pick up the red cube...","steps":92,
 "actions":[[...7...], ...],
 "actions_flat":[...644 numbers...]}
```

`vla_node` 는 `actions_flat` 을 7개씩 잘라 92개 `Action` 을 만든다. 오류 응답은 `{"ok":false,"error":"..."}` 이고 HTTP 400 이다.

## 8. 한계와 다음

- 공개 HF `anuaju/smolvla_openmanipulator` 는 탁자 밖 카메라 데이터라 우리 D435 에 그대로는 안 맞는다. 필요하면 우리 시뮬 D435 시연으로 파인튜닝한다.
- VLA 의 성공한 pick/place 는 아직 실측하지 않았다. 지금 확인된 것은 sidecar 로드와 응답, `vla_node` 경로, 4 Hz 큐와 리밋과 상태다.
- 노란 퍽은 `pick` (MoveIt 결정적) 을 쓴다. VLA 는 빨강/파랑 학습 정책용이다.

## 9. VLA 와 MoveIt 의 관계

`vla_node` 는 **MoveIt goal 을 보내지 않는다.** (`vla_node.cpp` 에 MoveIt 호출이 없다.)

- VLA sidecar 가 `92 x 7` 행동 청크 (베이스 v/w + 관절 4 + 그리퍼) 를 돌려준다.
- `vla_node` 가 4 Hz timer 로 `cmd_vel_nav` (Twist) 와 `arm_joint_command` (JointState) 를 직접 낸다.
- MoveIt goal (`move_action`, [srf-manipulation](../../../libs/srf-manipulation/README.md)) 은 `pick_place` 의 결정적 pick/place 가 쓴다 ([manipulator_KO.md](manipulator_KO.md)).

즉 VLA 는 목표 자세를 MoveIt 에 넘기는 상위 계획기가 아니다. 학습된 저수준 행동 정책이다. 목표 자세 기반으로 바꾸려면 행동 head 가 관절이 아니라 TCP 자세나 경유점을 내도록 새로 학습하고, `vla_node` 가 그 목표를 `move_action` 으로 보내야 한다. 지금 모델 출력 (관절) 을 MoveIt goal 로 바꾸려면 별도 IK 가 필요하고, 학습한 궤적을 버리게 된다.

- 안전한 결정적 pick/place: `pick_place` → MoveIt
- 학습된 빨강/파랑 큐브 pick: `vla` → 관절 행동 청크 (MoveIt 안 씀)
