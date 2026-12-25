[English](teacher.md) · 한국어

# VLA 선생 — `ml/vla/teacher.json`

**목표**: 사람 없이, VLA 가 따라 할 "잘 집은 시범" 을 수천 개 만든다.
시뮬레이터 안에서는 물체의 진짜 자리를 아니, **스크립트로 된 선생** 이 그 정답을 보고 집고 그 동작을 정답으로 적는다.
배운 VLA 는 정답을 못 보고 그림과 팔 상태만 본다 — 선생은 "답안지를 보고 푸는 선생님", VLA 는 "선생님이 푸는 것만 보고 배우는 학생" 이다.

선생 코드: `simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`). 값만 `ml/vla/teacher.json` 으로 빼 두어 다시 빌드하지 않고 바꿀 수 있다.

## 1. 에피소드 하나 (`--pick-only`, 지금 쓰는 시범)

```text
마구 섞은 장면 (normal 60 % / multi, 목표 종류 can·pet·paper, 물품 2~5 개, 상자 1~3 개는 seed 로 — 코드가 넣는 장애물·사람·지게차 값은 아무 일도 안 한다)
   │  목표는 팔이 닿는 곳: 어깨에서 0.10~0.50 m · 옆으로 ±90° · 누운 물품은 긴 축 각도가 고르게 · 30 % 는 벽·상자·수거함에서 0~5 cm 옆
   │  목표를 그 종류에서 가장 가까운 물품으로 한다 (지시에는 종류만 있으니 그림만 보고 고를 수 있어야 한다)
   ▼
pregrasp (위) → descend → close → lift (든 자세에서 끝) — 진짜 미션의 MoveIt 집기와 같은 방법, 같은 값
   │  10 Hz 마다 관측 (손목 색 · 맞춘 깊이 · 관절 위치/속도/전류 · odom · 라이다) 과 선생의 동작을 적는다
   ▼
episodes.jsonl 의 한 줄 (success · reason · fail_phase · 집기 분포) + episodes/<번호>/{rgb, depth_aligned, steps.jsonl}
```

- 미션의 집기가 위 자세와 쥐는 자세를 둘 다 계획할 수 있는 목표 자리만 쓴다.
- **몸은 서 있다** (바퀴 동작은 늘 0). 다가가기는 미션 코드의 일이라 시범에 없다.
- **집기 = 미션의 MoveIt 집기** (skill_pick_depth 의 정해진 동작, `engine/nodes/mission/skills/pick.cpp`): 값은 미션 정책 파일
  (`artifacts/srf_recycling_ws/configs/policy/mission/<SRF_MISSION_POLICY, 기본 default>.yaml` 의 `pick`) 에서 그대로 읽는다 — teacher.json 에 다시 적지 않는다.
  - 쥘 점: 물체 가운데 위, 높이는 `grip_height` (`engine/nodes/mission/grasp.hpp`, 미션과 같은 함수) — 선 물품은 꼭대기에서 `standing_grip_below_m` 아래, 누운 물품은 높이의 30 % (`lie_z_*`).
  - 손목: 닿는 각도 4 개까지, `wrist_standing_deg` (선 것) 나 `wrist_lying_deg` (누운 것) 에 가까운 차례로 (`wrist_order`, 미션의 arm_to 와 같다) → IK · 충돌 (손가락 ↔ 바닥은 뺀다) → 엔진의 MoveIt 궤적 (`plan_trajectory`, 관절 공간 — 미션의 arm_to 는 cartesian=false).
  - 위 자세 (`pre_grasp_m`) 로 `grip_open` · `arm_fast` → `arm_sweep` 으로 내려가기 → 관절은 그대로, `grip_closed` · 0.5 s → `arm_sweep` × 0.5 로 위로. 동작마다 궤적 시간 + 0.5 s 뒤에 끝난다 (엔진의 joint_trajectory_controller 처럼 도착은 확인하지 않는다).
  - 끝에 쥐고 있으면 성공 — 한 번도 못 쥐었으면 `missed`, 쥐었다가 들다 떨어뜨렸으면 `lost_on_lift`.
- **흔들기 시험** (적지 않는다): 성공한 에피소드는 든 자세에서 joint1 을 ±`shake_amp` 로 흔든다; 떨어지면 `lost_on_shake` 로 실패.
- 4 s 동안 나아가지 않으면 `stuck`; IK 가 없으면 (또는 안 부딪히는 해가 없으면) 단계 이름과 함께 `ik`. **성공한 에피소드만** 학습에 쓴다 (`to_lerobot.py`).
- **DART** (`--dart`, 기본 0.5 = 에피소드의 절반): 실제로 하는 동작에 가끔 잡음을 넣고 라벨은 깨끗하게 둔다 → "어긋났을 때 되돌아오는 법" 을 배운다.
- 손목 카메라를 단 자세는 에피소드마다 조금 흔든다 (`cam_jitter_*`, 그릴 때만) → 진짜로 달 때의 오차에 덜 흔들리게.

`--pick-only` 없이는 옛 꼴의 에피소드가 나온다 (0.45~0.85 m 떨어져 시작해 바퀴로 다가가 집는다: reach → approach → …). `standoff_pick` · `base_*` · `approach_tol_*` · `align_tol_*` · `joint_step_*` · `pregrasp_*` · `descend_*` · `lift_*` · `grasp_*` · `pet_lying_shift` · `reach_*` 는 그때만 쓴다 (pick-only 의 값은 미션 정책 파일에서 온다).

## 2. 값

`teacher.json` 에 없는 키는 `vla_demos.cpp` 의 `TeacherConfig` 기본값을 쓴다.

| 키 | 지금 값 | 단위 | 뜻 |
|---|---|---|---|
| `ready_pose` | [0, −1, 0.3, 0.7] | rad ×4 | 접은 (주행) 자세 — 에피소드의 시작 |
| `shoulder_offset` | 0.08 | m | base_link → 팔 어깨 (joint1) 의 x 거리 |
| `joint_step_min` / `_max` | 0.05 / 0.25 | rad / 0.25 s | 한 걸음에 관절이 바뀌는 한도 — 에피소드마다 이 사이에서 뽑는다 (빠른 팔과 느린 팔을 모두 배우게) |
| `ready_tol` | 0.05 | rad | 자세에 닿았다고 보는 문턱 |
| `pregrasp_dz` / `pregrasp_pitch` | 0.07 / 35 | m / deg | 쥘 점 위의 높이 · 손목을 숙인 각도 (누운 물품) |
| `descend_dz` / `descend_dz_lying` / `descend_pitch` | 0 / 0 / 45 | m / m / deg | 내려가는 높이 (선 것 / 누운 것) · 손목 각도 |
| `lift_dz` / `lift_pitch` | 0.12 / 20 | m / deg | 드는 높이 · 손목 각도 |
| `grasp_below_top` | 0.045 | m | 선 물품: 꼭대기에서 이만큼 아래를 쥔다 |
| `grasp_min_z` / `grasp_min_z_lying` | 0.03 / 0 | m | 쥐는 가장 낮은 높이 (선 것 / 누운 것) |
| `pet_lying_shift` | (기본 0.023) | m | 누운 페트: 쥘 자리를 병 가운데에서 바닥 쪽으로 옮긴 만큼 |
| `reach_x` / `reach_z` / `reach_pitch` | 0.22 / 0.16 / 30 | m / m / deg | 옛 에피소드: 처음에 손끝을 뻗는 점 |
| `shake_amp` / `shake_count` | 0.15 / 1 | rad / 번 | 흔드는 크기 · 횟수 |
| `pick_r_min` / `pick_r_max` | (기본 0.10 / 0.50) | m | 목표 자리: 어깨 → 물체 가운데의 거리 |
| `pick_bearing_max` · `pick_lying_axis_max` | (기본 90) · 30 | deg | 목표의 옆 각도 · 누운 긴 축 각도의 범위 — 진짜 미션은 20° 넘게 어긋나면 VLA 에 넘기기 전에 몸을 다시 맞춘다 (realign_off_rad 0.35). 60° 를 넘으면 손목이 충분히 못 돌아 선생도 1~2 % 만 집었다 |
| `pick_wall_ratio` | (기본 0.3) | - | 목표가 벽·상자·수거함 옆에 있는 에피소드의 몫 |
| `cam_jitter_m` / `cam_jitter_deg` | (기본 0.003 / 1.5) | m / deg | 손목 카메라를 단 자리의 흔들림 |
| `standoff_pick` · `base_*` · `approach_tol_*` · `align_tol_*` | 0.24 · … | | 옛 에피소드 (바퀴로 다가가기) 에만 |

## 3. 맞추고 확인하기

```bash
./ml/vla/teacher-eval.sh                               # 그림 없이 2400 번 (N · JOBS · OUT · VLA_TEACHER 로 바꾼다)
# → artifacts/datasets/vla/teacher-eval/report.md : 전체 성공 · 실패 까닭 (reason@phase) · 거리 · 옆 각도 · 누움 · 벽까지 거리 · 종류 · 물품별 성공
#   90 % 아래는 '!', 30 번이 안 되면 '?' — 이 구간은 시범이 적거나 나쁘다
```

선생을 눈으로 보기 (창이 필요하다):

```bash
$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out /tmp/vla-view --episodes 5 --seed 7 --pick-only --dart 0 --view
```

`--view` 는 손목 카메라 그림과 지금의 단계 · 걸음 · 동작을 보여 준다.
`teacher.json` 을 고쳐도 이미 만든 시범은 안 바뀐다 → 다시 만들어야 한다: `FORCE=1 VERSION=<새 이름> ./ml/vla/make-data.sh`, 그다음 `./ml/vla/train-smolvla.sh`.
