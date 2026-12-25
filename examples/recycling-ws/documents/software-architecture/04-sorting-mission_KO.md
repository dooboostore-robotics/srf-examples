[English](04-sorting-mission.md) · 한국어

# 04. 분리수거 미션 자세히

[차례](README_KO.md) · 규칙 요약: [../mission.md](../mission_KO.md)

미션은 스킬 `recycle` 이다 (`engine/nodes/mission/skills/recycle.cpp`). 다른 스킬 — 다가가기, 가까이 다가가기, 집기, 넣기 — 을 이어 부르는 고리이고, 그 스킬 하나하나는 viz 에서 따로 돌릴 수도 있다.

## 전체 흐름

```mermaid
flowchart TD
  A[시작: 찾는 것 = can · pet · paper<br/>검출 켜기] --> S[다음 자리: 여기 → search_11 → search_12 → search_13]
  S --> L[제자리에서 한 바퀴, 2 s 까지 보기]
  L --> C{찾는 종류의<br/>가장 가까운 shape 마커?}
  C -->|없다| S
  C -->|있다| P[다가가기 → 깊이로 가까이 다가가기]
  P -->|2 번 실패: 건너뛴다| C
  P --> G[집기, 3 번까지]
  G -->|3 번 실패: 건너뛴다| C
  G -->|쥐었다| D[넣기: 던지거나 수거함에 놓는다]
  D -->|수거함 안: 그 종류는 끝| C
  D -->|떨어뜨림: 다시 본다| C
  S -->|자리를 다 썼거나 세 종류를 다 넣었다| H[robot_home → stow → 끝]
```

## 1. 보고 고르기

- **자리** — 지금 서 있는 곳, 그다음 `search_11` · `search_12` · `search_13`. 다른 `search_*` 마커에는 가지 않는다. 마커가 없거나 못 가는 자리는 로그에 경고를 남기고 지나간다.
- **둘러보기** — 자리마다 손목을 주행 자세에서 0.35 rad 들고 몸을 90° 씩 네 번 돌린다. 몸에서 0.26 m 안에 벽이나 상자가 있으면 돌지 않는다. 그다음 2 s 까지 본다. 이미 종류가 있고 2 방향 이상에서 5 번 이상 보인 마커가 있으면 바로 기다리기를 끝낸다.
- **목표** — `class` 가 찾는 종류인 `shape_*` 마커 가운데 가장 가까운 것. 빼는 것: 아직 종류가 없는 것, 상자, 이미 넣은 종류, 18 cm 보다 높은 것, 건너뛰기 목록의 자리에서 12 cm 안에 있는 것.
- **실패는 마커 번호가 아니라 자리로 센다** (12 cm 안). 사라진 마커는 새 번호로 돌아오기 때문이다.

## 2. 이동 (`drive`)

- **설 자리** — 목표 둘레의 원 (30 cm, 수거함은 50 cm) 위의 점 72 개 가운데, 로봇 몸이 지도의 빈 칸을 가장 많이 덮는 점, 그중 가장 가까운 점. 누운 물체는 긴 축의 양 끝이 먼저이고, 수거함은 approach 마커의 방향이 먼저다. viz 에 원과 고른 점이 보인다 (`goal_circle` · `goal_point`).
- goal 은 `bt_navigator` 의 `navigate_through_poses` 로 간다. Nav2 는 20 cm 안에서 멈추므로 마지막은 곧게 몰아 간다.
- **고개** — 물체로 갈 때는 joint1 과 joint4 가 카메라를 그 마커에 맞춰 둔다.
- **길에 뭐가 있으면** — 바로 앞의 상자 (지도 벽도, 수거함도, 목표 자신도 아닌 것) 는 팔로 쓸어 치우고, 8 s 동안 못 움직이면 3 번까지 더 한다. 앞이 벽이면 물러나고, 두 번째부터는 벽에서 떨어진 점을 거쳐 돌아간다.
- **포기** — 20 s 에 5 cm 도 못 가거나, 30 cm 안에서 한 바퀴 넘게 돌 때. Nav2 가 막혔다고 하면 물러나서 두 번 다시 한다 (`drive.stuck_retries`).
- **나르는 동안** — 1 s 넘게 손이 비었으면 물체를 떨어뜨린 것이다. 차체 위에 떨어졌을 수 있어 팔로 위를 쓴다.
- 결과에 `error_code` 가 있으면 액션이 `Succeeded` 라고 해도 실패로 센다.

## 3. 다가가서 집기

```mermaid
flowchart TD
  A[다가가기: 마커까지 간다] --> F[가까이 다가가기: 깊이 그림 한 장으로 잰다]
  F --> Q{긴 축을 따라<br/>팔이 닿나?}
  Q -->|아니다| R[바로 놓기: 팔로 당겨 뺀다] --> F
  Q -->|닿는다| T{종류를 아나?}
  T -->|상자거나 이미 넣은 종류| X[건너뛴다]
  T -->|찾는 종류| V{pick.vla.enabled}
  V -->|아니다| K[정해진 동작: 위 → 아래 → 닫기 → 들기]
  V -->|그렇다| W[VLA, 3 번]
  W -->|못 쥠, fallback| K
  W --> H{쥐었나?}
  K --> H
```

- **가까이 다가가기** (`approach_fine`) — 물체를 내려다보고, 지금 깊이 그림에서 가운데 · 꼭대기 · 긴 축을 재고, 거기서 쥘 수 있는지 팔 기구학에 묻는다. 미션에서는 더 좋은 각도를 찾아 빙 돌지 않는다. 한 번 곧게 들어갈 수 있고, 그래도 "못 쥔다" 면 팔로 물체를 바로 놓고 (`reorder_depth`) 한 번 더 잰다.
- **종류** — 다가가는 동안 검출기가 던진 표. 끝까지 모르는데 남은 종류가 하나뿐이면 그것으로 보고, 아니면 실패로 센다. 세 번이면 그 물체를 건너뛴다.
- **정해진 동작** (`skills/pick.cpp`) — 손목은 선 물체에 88°, 누운 물체에 60°. 그리퍼를 열고 8 cm 위로 → 내려가기 → 닫고 0.5 s 있기 → 천천히 들기 → 그리퍼를 닫은 채 주행 자세.
- **VLA** — [03](03-ai-responsibilities_KO.md#vla-서버--vla_pilot) 을 본다.
- **쥐었나?** — 그리퍼 전류 0.30 A 이상 (`pick.hold_current_a`). 전류를 못 읽으면, 그리퍼가 끝까지 안 닫힌 것 (−8 mm) 을 쥔 것으로 본다.

## 4. 넣기 (`deliver`)

1. 그 종류의 `role=bin_approach` 마커와 `kind=bin` 구역을 찾아 그리로 간다. 하나라도 없으면 실패.
2. **던지기** — `deliver.toss_ratio` (0.5) 의 확률로, 수거함 가운데가 0.30 m 앞에 오게 서서 팔을 휘두르며 도중에 그리퍼를 연다. 종이는 던지지 않는다 (`toss_paper: false`): 멀리 안 날아간다. 4 s 안에 수거함 앞에 새 마커가 생기면 밖에 떨어진 것이다.
3. **놓기** — 아니면 수거함 앞면이 0.17 m 앞에 올 때까지 3 cm/s 로 다가가 (라이다; 물체가 가리면 지도의 수거함 구역), 손을 수거함 위, 테두리보다 6 cm 높은 곳으로 옮기고 연다. 손끝이 수거함 구역 + 1 cm 안이었을 때만 넣은 것으로 센다.
4. 들어온 길로 나간다: 들어선 점까지 곧게 뒤로.

## 5. 다시 시도와 끝

| 실패한 것 | 하는 일 |
|---|---|
| 다가가기 또는 가까이 다가가기 | 한 자리에 2 번, 그다음 건너뛴다 |
| 종류를 끝까지 모름 · 집기 | 3 번, 그다음 건너뛴다 |
| 넣기 실패, 아직 쥐고 있다 | 내려놓지 않고 두 번 더; 그다음 놓아주고, 3 번이면 건너뛴다 |
| 가는 길이나 수거함 옆에 떨어뜨렸다 | 그 물체까지 넣어 가장 가까운 마커를 다시 고른다 |
| 이 자리에 목표가 안 남았다 | 다음 자리 |

세 종류를 다 넣었거나 자리를 다 쓰면 검출을 끄고 `robot_home` 으로 가서 팔을 접는다. **두 경우 모두 상태는 `done` 이다**: 수거함에 정말 무엇이 들었는지는 결과의 `placed` 와 `missing` 을 본다.

## 스킬 목록

`engine/nodes/mission/skills/skills.cpp`. goal 은 문장이거나 `{"skill": 이름, …}`. 도는 스킬과 자원이 겹치면 (카메라는 빼고) 거절한다.

| 스킬 | 이름 | 자원 | 계속 도나? | 하는 일 · 인자 | 코드 |
|---|---|---|---|---|---|
| `recycle` | 분리수거 | 팔 · 바퀴 · 그리퍼 · 카메라 | | 이 문서 | `skills/recycle.cpp` |
| `approach` | 3D 마커 중 가까운 곳으로 접근 | 팔 · 바퀴 · 카메라 | | `{target?}` — 그 shape 마커로, 없으면 가장 가까운 것으로 간다 | `skills/approach.cpp` |
| `approach_fine` | 3D lockon 마커 접근(depth) | 팔 · 바퀴 · 카메라 | | `{moves?}` — 깊이로 재며 팔이 닿을 때까지 움직인다 (9 번; 미션은 0 을 쓴다) | `skills/approach.cpp` |
| `reorder_depth` | 3D lockon 마커 재정렬(depth) | 팔 · 그리퍼 | | 벽이나 구석에서 물체를 당겨 뺀다 | `skills/reorder.cpp` |
| `pick_depth` | 3D lockon 마커 pick(depth) | 팔 · 그리퍼 | | 놓인 자리에서 집는다; 몸은 안 움직인다 | `skills/pick.cpp` |
| `pick_vla` | 3D lockon 마커 pick(VLA) | 팔 · 그리퍼 | | 같은 것을 VLA 로만, fallback 없이 | `skills/pick.cpp` |
| `place` | 넣기 | 팔 · 바퀴 · 그리퍼 · 카메라 | | `{category?}` 쥔 물체를 그 수거함에 넣는다 (`deliver`) | `skills/grip.cpp` |
| `bin_approach` | pick 한 것의 회수통 approach 로 이동 | 팔 · 바퀴 · 그리퍼 | | 넣기의 1 단계 | `skills/grip.cpp` |
| `bin_close` | 회수통으로 approach | 팔 · 바퀴 · 그리퍼 | | 수거함 앞면까지 | `skills/grip.cpp` |
| `bin_place` | 회수통에 place | 팔 · 바퀴 · 그리퍼 | | 수거함 위에서 놓는다 | `skills/grip.cpp` |
| `home` | 처음 위치로 | 팔 · 바퀴 · 그리퍼 | | 하던 것을 멈추고 `robot_home` → stow | `mission_manager_node.cpp` |
| `track` | 트래킹 | 팔 · 그리퍼 · 카메라 | 예 | 팔 관절 넷으로 그림을 보며 물체를 손가락 사이의 + 에 맞춘다 | `skills/track.cpp` |
| `drive_track` | 주행 트래킹 | 카메라 | 예 | 주행 자세를 지키며 joint1 만 돌려 물체를 + 에 맞춘다 (주행과 나란히 돈다) | `skills/drive_track.cpp` |
| `goto` | 이동 | 팔 · 바퀴 · 그리퍼 | | `{x, y, yaw?}` 또는 `{marker}` — 미션과 같은 `drive()` | `skills/goto.cpp` |
| `look_around` | 둘러보기 | 팔 · 바퀴 · 그리퍼 · 카메라 | | 팔 높이 셋에서 joint1 을 끝에서 끝까지 돌린다; 못 본 쪽이 남으면 몸을 반 바퀴 돌린다. 결과 = 새 마커 | `skills/look_around.cpp` |
| `clear` | 치우기 | 팔 · 바퀴 · 그리퍼 · 카메라 | | 몸 앞 0.6 m 안을 막은 것에 다가가 깊이로 재고 팔로 쓸어 낸다 | `skills/clear.cpp` |
| `pose` | 자세 | 팔 · 그리퍼 | | `{name}` — `manipulator.json` 의 자세 (stow · cruise) | `skills/pose.cpp` |
| `action` | 행동 | 팔 · 그리퍼 | | `{name}` — `manipulator.json` 액션의 자세 차례 (push/pull/knock_…) | `skills/action.cpp` |
| `grip_check` | 잡기 확인 | 없음 | 예 | 1 s 마다: 쥠 / 빔 / 모름 + 그리퍼 mm + 쥔 종류 | `skills/grip.cpp` |
| `remember` | 기억 | 없음 | | `{name, x?, y?, yaw?, category?, forget?}` 기억 마커를 넣거나 뺀다 | `mission_manager_node.cpp` |

## 중요한 값

`artifacts/srf_recycling_ws/configs/policy/mission/default.yaml` (설명과 범위는 `schema.yaml`, 코드의 기본값은 `engine/nodes/mission/mission_policy.hpp`).

| 값 | 기본 | 뜻 |
|---|---|---|
| `search.body_turn_speed` | 0.5 | 둘러볼 때 도는 빠르기 (rad/s) |
| `drive.stall_s` / `stall_move_m` | 20 / 0.05 | 못 움직이는지 보기 |
| `drive.spin_limit_deg` / `spin_radius_m` | 360 / 0.30 | 제자리에서 도는지 보기 |
| `drive.stuck_retries` | 2 | Nav2 가 막혔다고 한 뒤 다시 해 보는 수 |
| `lockon.pick_x_m` | 0.22 | 집을 때 물체까지 두고 싶은 거리 (몸 앞 끝에서 15 cm) |
| `pick.grip_open` / `grip_closed` | 0.0175 / -0.010 | 그리퍼 (m). 19 mm 는 끝에 닿아 과부하가 걸린다 |
| `pick.hold_current_a` | 0.30 | 쥔 것으로 보는 전류 |
| `pick.pre_grasp_m` | 0.08 | 내려가기 전, 쥘 점 위의 높이 |
| `pick.vla.enabled` / `attempts` / `fallback` | false / 3 / true | VLA 집기 |
| `pick.vla.execute_steps` / `hz` / `timeout_s` | 2 / 10 / 40 | VLA 를 다시 묻는 간격 · 빠르기 · 한도 |
| `pick.vla.url` | `http://pa200.local:8766/act` | VLA 서버 (model.json 의 `vla.url` 이 있으면 그것이 먼저) |
| `deliver.bin_stop_m` / `inside_margin_m` / `backoff_m` | 0.17 / 0.01 / 0.05 | 넣기 |
| `deliver.toss_ratio` / `toss_center_m` / `toss_paper` | 0.5 / 0.30 / false | 던지기 |

정책 파일에는 옛 lock-on 흐름의 값이 아직 있다 (`lockon.*` 의 대부분, `approach.turns_rad`, `pick.align.*`, `pick.realign_*`, `search.max_tries`, …). 읽고 검사하지만 코드는 이제 쓰지 않는다.

다른 설정 파일: 팔 자세 `artifacts/srf_recycling_ws/configs/poses/manipulator.json`, 모델과 서버 고르기 `artifacts/srf_recycling_ws/configs/ml/model.json`, 겨냥과 VLA 관절 보정 `artifacts/srf_recycling_ws/configs/offset/<real|sim>_vla_gripper_offset.json`, 검출 거르기와 그리퍼 가림 `artifacts/srf_recycling_ws/configs/detector/`.

[이전: AI 서버와의 경계](03-ai-responsibilities_KO.md) · [다음: 통신과 취소](05-communication-and-cancel_KO.md)
