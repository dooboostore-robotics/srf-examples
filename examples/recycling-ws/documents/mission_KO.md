[English](mission.md) · 한국어

# 미션 명세 — 분리수거 (지금 코드 기준)

> 이 문서에는 **소스 코드에서 확인한 것만** 적는다. 코드가 바뀌면 이 문서도 같이 고쳐야 한다.
> 구조와 노드 설명: [software-architecture/README.md](software-architecture/README_KO.md)

## 1. 목표 (한 문장)

로봇이 막힌 미로를 돌아다니며 **캔 하나, 페트병 하나, 종이 하나** (종류마다 하나씩) 를 찾아 집고, 저마다 자기 종류의 수거함에 넣은 뒤, 출발한 자리로 돌아온다.

- "종류마다 하나씩": 한 종류를 넣으면 그 종류는 더 찾지 않는다. 세 종류를 다 넣었거나 탐색 지점을 다 쓰면 미션이 끝난다 (`engine/nodes/mission/skills/recycle.cpp`).
- 로봇: TurtleBot3 Waffle Pi + OpenMANIPULATOR-X (4 축 팔 + 그리퍼) + 손목 RealSense D435 (색과 깊이). 미션 판단에 쓰는 카메라는 **손목 RealSense 하나뿐** 이다.

## 2. 경기장과 지도 마커

경기장은 지도 하나 (`artifacts/srf_recycling_ws/maps/recycling_facility/markers.yaml`; 지금 고른 지도는 `artifacts/srf_recycling_ws/maps/map.json`) 와 그 위의 마커로 정해진다. 로봇은 **카메라로 수거함을 찾지 않는다** — 지도의 마커로 수거함 자리를 안다.

| 마커 | 뜻 | 미션이 쓰는 곳 |
|---|---|---|
| 구역 `kind: cell` · `gate` | 미로 칸과 칸 사이 통로 (지도에 있으면) | viz 에서 그려 보내는 칸 단위 길 (`engine/nodes/nav/nav_cell_planner_node.cpp`); 미션에는 없어도 된다 |
| `search_11` · `search_12` · `search_13` (`kind: search`) | 미션이 이 차례로 들르는 자리. 지도에 다른 `search_N` 이 있어도 미션은 가지 않는다 | `skills/recycle.cpp` |
| 구역 `kind: bin` + `category` (can · pet · paper) | 수거함 상자 (자리, 크기, 높이) | 넣을 자리 · "수거함 안에 들어갔나" 확인 (`mission_manager_node.cpp`) |
| `bin_30/31/32_approach` (`role: bin_approach`, `category`) | 수거함 앞에 설 자리 | 넣으러 갈 때의 goal (`mission_manager_node.cpp`) |
| `robot_home` (`role: start`) | 출발하고 돌아오는 자리 | 끝날 때 돌아가는 곳 |

물체는 PC 의 프로그램 `object_detector` 가 지도에 **잠깐 있다 사라지는 마커** 로 올린다 (`owner=object_detector`, `kind=dynamic`). 미션은 `shape_<번호>` 에서 목표를 고른다. 깊이로 찾은, 바닥에 놓인 물체이고 검출기가 투표한 종류가 `class` 에 있다. `item_<종류>_<번호>` 와 `box_<번호>` 는 검출 자체를 이어 붙인 것이다 ([문서 03](software-architecture/03-ai-responsibilities_KO.md#지도-마커-두-가지)).

## 3. 명령

명령은 액션 `recycle` 의 goal 문자열 하나다: 문장이거나 JSON 스킬 (`mission_manager_node.cpp`).

| 명령 | 하는 일 |
|---|---|
| `분리수거해` (또는 `recycle`) | 이 문서의 미션 전체 |
| `중지하고 처음위치로` (`처음`+`위치/자리`, `원위치`, `복귀`, `home` 도 된다) | 하던 일을 멈추고 `robot_home` 으로 가서 팔을 접는다 |
| `{"skill": 이름, …}` | 스킬 하나 (집기 · 넣기 · 이동 · 자세 …) — [문서 04](software-architecture/04-sorting-mission_KO.md#스킬-목록) |
| 서비스 `recycle/stop` | 모든 스킬을 멈춘다 (로봇은 그 자리에 있는다) |

명령 문장 뒤에 붙일 수 있는 것 (`mission_manager_node.cpp`):

- `policy=이름` — 정책 파일 `artifacts/srf_recycling_ws/configs/policy/mission/<이름>.yaml` (없으면 환경 변수 `SRF_MISSION_POLICY`; 기본 `default`)
- `vla=on|off` — 집기를 VLA 서버에 맡길지
- `planner=claude|script` — 읽어서 보여 주기는 하지만, 집기 코드는 이제 AI 서버에 묻지 않는다
- `fallback=on|off` — VLA 가 못 쥐었을 때 정해진 동작으로 집을지

## 4. 미션 흐름

```mermaid
flowchart TD
  S[분리수거해] --> L[검출 켜기 · 제자리에서 한 바퀴 · 보기]
  L --> K{찾는 종류의 shape 마커가 있나?}
  K -->|있다, 가장 가까운 것| C[그리로 간다 → 깊이로 잰다 → 종류 확인]
  K -->|없다| R[다음 자리: search_11 → 12 → 13]
  R --> L
  C -->|못 닿는다, 2 번| F[이 물체는 건너뛴다] --> K
  C --> P[집기: 정해진 동작 또는 VLA]
  P -->|못 쥠, 3 번| F
  P -->|쥐었다| B[수거함으로: 던지거나, 17 cm 앞에 서서 위에서 놓는다]
  B -->|떨어뜨렸거나 밖이다| K
  B -->|수거함 안| X{세 종류를 다 넣었나?}
  X -->|아니다| K
  X -->|그렇다| H[robot_home → 팔 접기 → 끝]
  R -->|남은 자리가 없다| H
```

단계 이름은 `recycle/status` 의 `phase` 로 나온다: `탐색 지점` → `둘러보기` → `보기` → `다가가기` → `줍기` → `넣기` → `bin 이동` → `던지기` 또는 `bin 접근` → `place`. 주요 단계에서는 버저도 울린다 (`buzzer/play`).

### 왜 이렇게 하나

- **서서 본다**: 자리마다 제자리에서 한 바퀴 돈다. 3D 재구성은 0.8 m 쯤 안의 물체만 알려 주고, 한 번 본 것은 기억한다 — 가는 방향만 보았더니 로봇 바로 옆의 물체를 놓쳤다.
- **종류가 있는 마커만**: 진짜 로봇에서는 바닥이나 벽 조각도 재구성이 물체로 내놓는다. 검출기가 준 종류가 없으면 건드리지 않는다.
- **멀리서는 지도, 가까이서는 깊이**: 마커는 거기까지 가는 데 좋고, 쥐기 직전에는 새 깊이 그림 한 장이 더 정확하다.
- **수거함은 지도에서**: 수거함 자리는 바뀌지 않으니 카메라로 다시 찾을 까닭이 없다.

## 5. 성공, 실패, 건너뛰기

| 판정 | 기준 (코드) |
|---|---|
| 쥐고 있다 | 그리퍼 전류 ≥ `pick.hold_current_a` (0.30 A). 전류를 못 읽으면, 그리퍼가 끝까지 안 닫힌 것을 쥔 것으로 본다 |
| 넣었다 (성공 하나) | 놓기: 놓는 순간 손끝 (지도) 이 수거함 구역 상자 + 1 cm 안 (`deliver.inside_margin_m`). 던지기: 4 s 안에 수거함 앞에 새 마커가 안 생긴다 |
| 나르다 떨어뜨렸다 | 가는 중에 1 s 넘게 손이 비었다 → 팔로 차체 위를 쓸고, 가장 가까운 마커를 다시 고른다 |
| 미션 `done` | 세 종류를 다 넣었다, **또는 탐색 지점을 다 썼다**. 결과의 `placed` 와 `missing` 으로 어느 쪽인지 안다 |
| 미션 `failed` | 팔 자세가 없는 등, 움직이기 전의 오류 |
| 미션 `stopped` | `recycle/stop` · 새 명령 · 액션 취소 |

**"보류" 라는 판정은 따로 없다.** 확실하지 않다고 "보류" 상태로 멈추지 않고, 그 물체 하나를 건너뛰고 다른 것을 찾는다. 건너뛴 것은 미션이 끝날 때까지 자리 (둘레 12 cm) 로 기억한다: 상자, 이미 넣은 종류, 너무 자주 실패한 물체.

## 6. 다시 시도

| 무엇 | 어떻게 |
|---|---|
| 물체까지 못 가거나, 거기서 못 쥔다 | 팔로 물체를 한 번 바로 놓고 다시 잰다; 2 번 실패하면 그 물체를 건너뛴다 |
| 종류를 모른다 · 집기 실패 | 3 번까지, 그다음 건너뛴다 |
| VLA 집기 | 3 번 (`pick.vla.attempts`); 그래도 못 쥐고 `pick.vla.fallback` 이 켜져 있으면 정해진 동작으로 집는다 |
| 넣기 실패, 아직 쥐고 있다 | 내려놓지 않고 두 번 더 |
| 길에서 막혔다 | Nav2 가 막혔다고 하면 물러나서 길을 다시 낸다 (2 번, `drive.stuck_retries`). 20 s 동안 5 cm 도 못 가거나 30 cm 안에서 한 바퀴 넘게 돌면 그 goal 을 포기한다 |
| 탐색 지점에 못 간다 | 다음 지점으로 간다 |

## 7. 정책 (숫자는 코드 밖에)

판단 문턱, 시간, 빠르기, 거리, 기능 켜고 끄기는 YAML 정책에 있다. **분리수거 명령마다 다시 읽으므로** 파일만 고치면 된다 — 다시 빌드하지 않는다 (`engine/nodes/mission/mission_policy.hpp`).

- `artifacts/srf_recycling_ws/configs/policy/mission/schema.yaml` — 항목, 형, 기본값, 범위
- `default.yaml` — 모든 값 · `vla.yaml` (default 를 물려받고 VLA 집기를 켠다) · `vla-local.yaml` (vla 를 물려받고 서버는 127.0.0.1)
- 집는 방법은 viz 의 VLA 패널에서 고른 `artifacts/srf_recycling_ws/configs/ml/model.json` 의 `planner.mode` (script · vla) 가 정책보다 먼저이고, 명령에 붙인 것이 그보다 먼저다 (`mission_manager_node.cpp`)

중요한 값은 [문서 04](software-architecture/04-sorting-mission_KO.md#중요한-값) 에 있다.

## 8. 시뮬레이터와 시험

- 시뮬레이터는 같은 엔진과 같은 미션 노드를 쓴다. 시뮬레이터에서는 검출기를 진짜처럼 늦고, 놓치고, 헷갈리게 할 수 있다 (`object-detector/object_detector_node.cpp`, `min_latency` · `item_drop_rate` · `item_flip_rate`).
- 단위 시험: `./run-tests.sh` — 목록은 [문서 06](software-architecture/06-safety-and-testing_KO.md#시험).
