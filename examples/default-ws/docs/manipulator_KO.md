[English](manipulator.md) · 한국어

# 매니퓰레이터: pick / place / 몸 위

결정적 pick 과 place 다. 학습 모델을 쓰지 않는다 (학습 모델은 [vla_KO.md](vla_KO.md)).
팔 제어는 [srf-manipulation](../../../libs/srf-manipulation/README.md) 이 한다.

## 1. 소스

| 파일 | 역할 |
|---|---|
| `engine/nodes/pick_place/pick_place_node.cpp` | nav2 접근, MoveIt 시퀀스, 그리퍼, 바닥/몸 place |
| `engine/nodes/llm_input/llm_input_node.cpp` | pick/place intent → `pick/command` |
| `engine/nodes/grasp_detector/grasp_detector_node.cpp` | 실기: D435 에서 물체 찾기 → `sim_graspable`, `grasp_info` |
| `simulator/main.cpp` | 시뮬: `sim_graspable` 발행, `sim/deck_free` 서비스 |
| `simulator/robots/waffle_pi_arm.hpp` | 시뮬 로봇 (`srf_simulator::robots::ArmRobot` 을 상속) |
| `configs/simulator/worlds/maze.yaml` | 월드: 노란 퍽 (`yellow_puck`) |
| `../../../libs/srf-simulator/src/robots/arm.cpp` | 시뮬 그립 판정 (손가락 접촉), 상판 접촉 |
| `../../../libs/srf-manipulation/src/arm_chain.cpp` | IK 실패 메시지 |

## 2. 그리퍼와 물체

| 항목 | 값 |
|---|---|
| 그리퍼 최대 벌림 | 약 6.2 cm (finger gap 2.44 cm + 2×1.9 cm) |
| 열림 명령 | `grip = 0.019` m |
| 닫힘 명령 (4 cm 퍽) | `grip = 0.008` m (`kPuckGrip`; 0 은 과폐쇄) |
| 닫힘 명령 (폭을 알 때) | `clamp((width − 0.002 − 0.0244) / 2, 0.006, 0.0175)` (폭 > 0.030 m 일 때) |
| 받는 폭 상한 | 0.072 m 보다 넓으면 pick 을 거부한다 |

월드 `configs/simulator/worlds/maze.yaml` 에 노란 퍽이 있다. 반지름 0.02, 높이 0.12, 위치 `(0.28, 0)`.

```yaml
yellow_puck: {extends: package://srf_simulator/objects/puck.yaml, color: [0.95, 0.85, 0.15], radius: 0.02, height: 0.12, mass: 0.03, friction: 0.5, pose: {x: 0.28}}
```

`puck.yaml` 기본 퍽은 지름 12 cm 다. 최대 벌림 6.2 cm 보다 커서 두 손가락이 닿지 않는다 (코드를 보고 한 추론이다. 실기나 시뮬에서 확인하지 않았다).

시뮬레이터는 `sim_graspable` 을 250 ms 마다 (4 Hz) 발행한다. 지금 코드는 이름이 `puck_3` 인 퍽의 위치를 보낸다 (`simulator/main.cpp:340`). 노란 퍽 `yellow_puck` 이 아니다. [열린 문제](#9-디버깅)를 본다.

```cpp
if (const auto* object = world->find("puck_3") /* 노란 퍽 */; object != nullptr) {
  pose.pose.position = {object->pose.x, object->pose.y,
                        object->z + object->height / 2.0};
}
```

## 3. pick 흐름

`llm_input` → `pick/command` → `PickPlaceNode::worker_loop` → `pick()`.

1. `approach()`:
   - 물체까지 거리 > 0.80 m → `navigate_to_puck()`: nav2 `NavigateToPose` 를 퍽 앞 0.34 m 자리로 보낸다. 지도와 위치 추정이 필요하다. 실패 메시지는 `지도/SLAM 확인` 이다.
   - 그 밖에는 로컬 전진/회전. 팔 베이스에서 0.25 m 앞에서 멈춘다. 3초 동안 가까워지지 않으면 `approach stalled`. 20초가 넘으면 `approach timeout`.
2. 물체 위치를 `base_link` 로 바꾼다.
3. 작업 영역 검사: `0.12 < x < 0.40`, `|y| < 0.22`. 밖이면 실패.
4. `move_to()` (MoveIt, joint-space, `goal.cartesian = false`):
   - `approach`: `x, y, center + 0.07`, pitch 35°, grip 0.019
   - `descend`: `x, y, center + 0.015`, pitch 45°, grip 0.019
   - `close`: 같은 자세, grip = 닫힘 값
   - `lift`: `x, y, center + 0.12`, pitch 20°, grip = 닫힘 값
5. `move_to()` 는 action 상태만 보지 않는다. `MoveGroupResult.error_code` 가 `NONE` 이 아니면 실패다. 결과는 45초까지 기다린다.
   `controller` 오류가 나면 controller 를 다시 켜고 한 번만 다시 보낸다.

## 4. place 흐름

`place` 는 `target` 으로 갈린다. 별도 intent 가 아니다.

| target | 뜻 | 순서 |
|---|---|---|
| `floor` (기본) | 바닥에 내려놓기 | `lower` z=0.06, pitch 45° → `open` → `retreat` z=0.24, pitch 20° |
| `body` | 로봇 상판에 올려놓기 | `body_approach` z=0.26 → `body_lower` z=0.17 → `body_open` → `body_retreat` z=0.26 |

- `lower` 가 IK 로 안 되면 z=0.07, pitch 35° 로 한 번 더 한다.
- `body` 의 `(x, y)` 는 `sim/deck_free` 가 준 빈 자리를 쓴다. 서비스가 실패하면 `(0.05, 0)` 을 쓴다.
  그 자리에서 실패하면 `(0.05, 0)` 으로 한 번 더 한다 (`body_retry`).
- `(0.05, 0)` 은 팔 베이스 (x = −0.092) 에서 14 cm 다. `(−0.03, 0)` (6 cm) 은 IK 최소 거리 밖이었다 (예전 측정값).
- 말로 나누는 법: `내려놔/바닥/다시 내려놔` → floor. `내 몸/몸 위/상판` → body.

## 5. pick/status 단계

`pick/status` 는 JSON 문자열이다. 단계 이름은 아래와 같다.

```text
pick:   executing → approach | navigating → descend → close → lift → done
place:  executing → body_approach → body_lower → body_open → body_retreat → done
        executing → lower → open → retreat → done
실패:   stage "error", "error" 필드에 이유
```

`approach` 와 `navigating` 은 `pick/status` 에 한 번씩 나온다. `move_to` 의 진행 값 (`progress`, `state`) 도 같은 토픽으로 나간다.

## 6. 시뮬레이터: 그립과 상판

시뮬 팔은 MuJoCo 물리로 돈다. 손가락이 물체에 닿아서 집힌다. 붙여 두는 방식이 아니다.

- **쥠 (`held`)**: 두 손가락 몸이 모두 같은 물체에 닿으면 `held = true` (`arm.cpp:227-231`).
- **상판 (`on_robot`)**: 쥐지 않았고, 몸통 (`base_link`) 에 닿았고, 높이 z > 0.08 이면 `on_robot = true` (`arm.cpp:232`). 로봇과 함께 움직인다.
- `held` 와 `on_robot` 인 물체는 충돌 해석에서 뺀다 (`srf_simulator/src/world.cpp`).
- 그립 판정은 `graspable` 인 물체만 본다. 지금 `graspable` 은 움직이는 물체 모두에 켜진다 (`solid.cpp:176`).

### 몸 위 빈 자리 (`sim/deck_free`)

D435 는 상판보다 낮고 앞에 있어서 상판을 볼 수 없다. 그래서 빈 자리는 로봇 모델과 물체 위치로 계산한다 (`simulator/main.cpp:72-100`). 계산은 시뮬레이션 루프에서 하고, 서비스는 그 값만 돌려준다.

```text
후보: x = 0.05 … −0.05 (0.01 간격), y = 0, ±0.04, ±0.08, ±0.10
제외: 팔 베이스에서 0.125 m 안 (0.09 + 퍽 반지름 0.02 + 여유 0.015) 또는 0.32 m 밖
      LDS 박스 근처 (0.069 m 안)
      상판 (z ≥ 0.08) 에 있는 물체와 겹침
선택: 첫 번째 빈 자리 (x = 0.05, y = 0 부터)
```

## 7. 시뮬 D435 에 팔 보이기

시뮬 D435 는 로봇 URDF 메시를 그린다 (`../../../libs/realsense-srf/simulator/src/hardware/simulated_realsense_hardware.cpp:94-116`). 팔과 그리퍼가 color/depth 에 보인다. VLA/VLM 이 팔 상태를 카메라로 볼 수 있는 전제다.

## 8. 실기 물체 검출 (grasp detector)

시뮬은 `sim_graspable` 을 world 에서 직접 낸다. 실기에서는 `GraspDetectorNode` 가 D435 color/depth 에서 물체를 찾아 같은 토픽을 낸다.

```text
camera/color/image_raw ─┐
camera/depth/...       ─┼→ HSV red / yellow / blue 마스크 → 가장 큰 윤곽 (넓이 ≥ 120 px)
                        │   depth 가까운 군집 → 3D 점
                        │   camera_color_optical_frame → odom (TF)
                        ▼
                sim_graspable (Path, odom)
                grasp_info   (String JSON: color, width, height, depth, x, y, z)
```

- `SRF_DEFAULT_WS_GRASP_DETECTOR` 가 기본 `1` 이다 (`real/main.cpp`). `0` 이면 끈다.
- OpenCV 가 없으면 노드는 빌드되지만 검출을 끈다 (`grasp_detector_node.cpp`: `실기 물체 검출 비활성`).
- `grasp_info` 와 `sim_graspable` 은 웹 Topics 에도 보인다.
- 실기 local approach 는 0.25 m 까지 실제로 전진한다.

## 9. 디버깅

- `pick/status` 를 AI 패널의 `action` 줄에서 본다.
- `IK 도달 불가 (pos err ...)` → 목표가 작업 영역 밖이거나 최소 도달 거리 밖이다 (`arm_chain.cpp`). body 는 `x = 0.05`, pick 은 `x ≈ 0.28` 을 기준으로 맞춘다 (예전 측정값).
- 팔이 안 움직이면 `MoveGroupResult.error_code` 와, `joint_state_mux` 에서 우선순위가 더 높은 것이 팔을 쥐고 있지 않은지 본다.
- **열린 문제**: 시뮬 `sim_graspable` 은 `puck_3` (위치 `(−1.987, 1.414)`) 을 보낸다. 노란 퍽 `yellow_puck` (위치 `(0.28, 0)`) 이 아니다. 어느 퍽을 보내야 하는지 정하지 않았다.

## 10. 예시 (명령 20개는 commands_KO.md)

전체 매니퓰레이터 명령 20개는 [commands_KO.md](commands_KO.md#1-매니퓰레이터-20)에 있다.

```text
"앞에 있는 노란색 퍽을 집어 올려"
  → intent=pick, target=yellow
  → 0.80 m 밖이면 nav2 (퍽 앞 0.34 m), 아니면 로컬 접근 (0.25 m 에서 멈춤)
  → approach → descend → close → lift
  → pick/status done, holding_ = true

"바닥에 내려놔" / "다시 내려놔"
  → intent=place, target=floor
  → lower z=0.06 → open → retreat

"잡은 물건을 내 몸에 올려놔"
  → intent=place, target=body
  → sim/deck_free 로 빈 (x, y) 선택
  → body_lower z=0.17 → open → retreat
  → 시뮬: on_robot 물체가 로봇과 함께 움직인다
```
