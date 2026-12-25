[English](06-safety-and-testing.md) · 한국어

# 06. 안전, 실패, 시험

[차례](README_KO.md)

## 목표

AI 의 답, 지도 마커, 검출이 틀려도 로봇이 다치거나 엉뚱한 곳으로 가지 않게, 코드가 **움직이기 전과 움직이는 동안** 스스로 확인한다. 모델은 안전장치가 아니다.

## 코드 안의 안전 확인

### 팔

- MoveIt goal 의 관절은 모두 한계로 자른다 — joint1~3 ±180°, joint4 (손목) −1.79 ~ 2.04 rad (넘으면 그리퍼가 아래팔에 부딪힌다) (`mission_policy.hpp`, `mission_manager_node.cpp`).
- 그리퍼 범위는 −10 ~ 17.5 mm. 19 mm 에서는 끝에 닿아 0.3–0.4 A 로 버티다가 과부하가 걸렸다 (`mission_policy.hpp`, `vla_pilot_node.cpp`).
- 집기 전에 쥘 점과 그 위의 점에 둘 다 팔이 닿아야 한다; 아니면 팔을 안 움직인다 (`skills/approach.cpp` · `skills/pick.cpp`).
- 팔 동작 사이에는 mux 가 넘어가는 시간을 기다린다 — 궤적의 앞부분이 먹혀 팔이 튀지 않게.
- 엔진이 켜지거나 OpenCR 이 다시 켜지면 팔을 접는다.

### 바퀴

- VLA 동작의 속도는 0.15 m/s 와 1.0 rad/s 로 자른다 (학습 데이터의 두 배 안) (`vla_pilot_node.cpp`). 엔진의 velocity_smoother 가 모든 명령을 다시 0.26 m/s 와 1.0 rad/s 로 자른다 (`engine/engine.cpp`).
- `collision_monitor` 는 Nav2 와 teleop 명령을 막지만 `cmd_vel_recycle` (일부러 다가가는 걸음) 은 보지 않는다. 대신 미션이 라이다로 스스로 멈춘다: 수거함 앞 0.17 m; 0.26 m 안에 뭔가 있으면 제자리에서 돌며 둘러보지 않는다; 물러날 때는 뒤쪽 라이다를 본다 (`back_out`).
- 주행 지켜보기: 20 s 동안 못 움직이거나 30 cm 안에서 한 바퀴 넘게 돌면 → 그 goal 을 포기한다 (`mission_manager_node.cpp`).

### 물체

- 나르는 단계마다, 그리고 놓기 직전에 쥐었는지 다시 확인한다.
- 놓을 때의 손끝이 수거함 상자 밖이면 성공으로 세지 않는다.
- 넣기에 실패했는데 아직 쥐고 있으면 내려놓지 않고 두 번 더 한다.

### 사람이 세우기 (E-STOP)

- 웹 Manipulator 탭의 E-STOP 단추는 `arm/stop` 을 부른다. 로봇은 MoveIt 궤적을 취소하고, 미션과 모든 스킬을 끝내고 (미션이 보낸 Nav2 goal 과 `vla_pick` 을 취소하고 바퀴를 세운다), 팔을 지금 자세로 잡아 둔다 (`robot_status_node.cpp`, `mission_manager_node.cpp`, `vla_pilot_node.cpp`).
- 저절로 다시 시작하는 것은 없다. 이어서 하려면 사람이 미션을 다시 시작해야 한다.
- viz 에서 보낸 Nav2 goal 은 세우지 않는다: viz 에서 따로 취소해야 한다.
- **이 웹 화면은 답을 확인하지 않는다**: 로봇이 끊겨 있어도 "E-STOP: 현재 자세 유지" 라고 보이니 로봇을 눈으로 확인해야 한다 (`viz/web/www/plugins/manipulator.js`). srf-manipulation 의 `manipulator` 패널 (웹 · Qt) 은 답이 없으면 빨간 글로 "멈췄는지 확인 못 했다" 라고 한다.

### 시간 한도

| 무엇 | 한도 |
|---|---|
| VLA 집기 한 번 | 40 s (`pick.vla.timeout_s`); 서버가 연달아 3 번 실패하면 끝 |
| 검출 요청 | 5 s (`ObjectDetectorNode::Options.detect_timeout`) |
| 집은 뒤 바닥 다시 보기 | 3 s (`pick.floor_check_s`) |

### 한계 (코드가 안 하는 것)

- 하드웨어 비상 정지나 모터 드라이버의 보호를 대신하지 않는다.
- `cmd_vel_recycle` 걸음은 충돌 감시 밖이다 — 라이다 (바닥에서 13 cm) 가 못 보는 낮은 물체에는 미션의 라이다 확인도 소용없다.
- 수거함이 찼는지는 모른다 (수거함은 지도 마커로만 안다).

## 실패 결과 읽기

| `state` | 뜻 |
|---|---|
| `done` | 스킬의 끝 조건을 채웠다 (분리수거: 세 종류를 다 넣었거나 탐색 지점을 다 썼다 — `missing` 을 본다) |
| `failed` | 까닭은 `error` 에 (예: "… 회수통 approach 마커가 없다", "팔: MoveIt 실패") |
| `stopped` | 멈춤 · 새 명령 · 액션 취소 |
| `rejected` | 다른 스킬이 같은 자원을 쓰고 있다 (까닭은 `skills/status` 의 `rejected` 에) |

분리수거 중에 물체 하나를 못 집거나 못 넣은 것은 미션 실패가 아니다 — 그 물체를 건너뛰고 미션은 이어진다 ([04](04-sorting-mission_KO.md#5-다시-시도와-끝)).

## 시험

```bash
cd examples/recycling-ws
./run-tests.sh     # build.sh tests 로 빌드한 뒤 srf_engine_tests · srf_simulator_tests · srf_bag_tests · srf_recycling_ws_tests 를 차례로 돌린다
```

`srf_recycling_ws_tests` 의 파일 (`CMakeLists.txt`):

| 파일 | 시험 | 보는 것 |
|---|---|---|
| `tests/test_mission_manager.cpp` | `mission_parse_command` · `mission_search_route_and_seen` · `mission_front_point_and_object_at` · `mission_front_extent` · `mission_aim_joints_gripper_faces_object` · `mission_parse_seen` · `mission_visual_servo_step` · `mission_drive_track_joint1` · `mission_grasp_height_and_wrist_order` | 명령 읽기, 탐색 길과 목표 고르기, 라이다의 앞쪽 점, 팔 겨냥과 그림을 보며 맞추는 기하, 주행 트래킹의 joint1, 쥐는 높이와 손목 각도 |
| `tests/test_mission_policy.cpp` | `mission_policy_schema_matches_code` · `mission_policy_default_file_clean` · `mission_policy_extends_and_errors` | schema 의 기본값 = 코드의 기본값, default.yaml 에 경고 없음, 물려받기 · 덮어쓰기 · 돌고 도는 것 · 틀린 값 |
| `tests/test_skills.cpp` | `skills_resource_reject_and_states` · `skills_continuous_stop` · `skills_arm_poses_file` · `skills_goto_goal_and_conflicts` · `skills_look_around_new_markers` | 자원이 겹치면 거절, 계속 도는 스킬 멈추기, `manipulator.json` 의 자세, 이동 goal, 둘러보기로 생긴 새 마커 |
| `tests/test_nav_cell_planner.cpp` | `nav_cell_route_goes_and_comes_back_through_gates` | 칸 / 통로 길로 갔다 오기 |
| `tests/test_vla_pilot.cpp` | `vla_reply_parse` · `vla_request_parts` · `server_base_url` · `vla_front_window` | VLA 답 읽기, multipart 요청, 서버 주소, 앞쪽 라이다 창 |

이것은 함수 단위의 시험이다. 미션 전체 (이동, 다가가기, 집기, 넣기) 는 시뮬레이터 창을 켜고 같이 보면서 시험하고, 숫자는 시뮬레이터의 정답과 로그로 확인한다 — 시뮬레이터에서 통과한 것을 진짜 로봇의 성공으로 세지 않는다.

[이전: 통신과 취소](05-communication-and-cancel_KO.md) · [차례](README_KO.md)
