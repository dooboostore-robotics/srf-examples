[English](README.md) · 한국어

# 지도 (`artifacts/srf_recycling_ws/maps/`)

## 목표

로봇이 자기 위치를 찾고 길을 내는 데 쓰는 **점유 격자 지도** 와, 미션이 찾아가는 **이름 붙은 자리 (마커) 와 구역** 을
지도마다 한 폴더에 같이 둔다. 지도와 마커가 같은 좌표계 (`map`) 를 쓰므로, "캔 수거함 앞으로 가" 같은 미션은
지도를 바꿔 끼워도 맞는 자리로 간다.

## 폴더 모양

```
artifacts/srf_recycling_ws/maps/
├── map.json              마지막으로 쓴 지도 (이름 · 마지막 자리)
├── recycling_facility/   기본 지도 (프로젝트 3 분리수거 미로)
│   ├── map.yaml          ROS map_server 형식 (그림, 해상도, 원점, 문턱)
│   ├── map.pgm           P5 8 비트 그림 (벽 0, 빈 곳 254, 모름 205)
│   └── markers.yaml      마커와 구역 (없으면 지도만 열고 경고를 적는다)
└── <다른 지도>/          같은 모양
```

`map.yaml` · `map.pgm` 은 ROS map_server/map_saver 와 같은 형식이라 ROS 와 주고받을 수 있다.

## 시뮬레이터를 켤 때 고르는 지도

`simulator/main.cpp` 가 엔진 (`engine/engine.cpp`) 의 `map_catalog` 노드에 넘긴다.

| 어떻게 | 고르는 지도 | 자리 |
|---|---|---|
| (옵션 없음) | `map.json` 의 마지막 지도; 그 폴더가 없으면 `recycling_facility` | 지도의 `role: start` 마커, 그리고 3 초 뒤 시뮬레이터가 진짜 시작 자리 (0.55, 0.55, 0°) 를 `initialpose` 로 보낸다 |
| `--map NAME` | `artifacts/srf_recycling_ws/maps/NAME/` | 위와 같다 |
| `--no-map` | 안 연다 | 없음 |
| `--slam` | 안 연다; 새 지도를 만든다 (cartographer `mapping` 모드) | 시뮬레이터가 `initialpose` 를 보내지 않는다 |

시뮬레이터는 켤 때마다 로봇을 시작 자리에 다시 놓으므로 `map.json` 에서 자리는 빼고 지도 이름만 이어받는다 (`restore = map`).
진짜 로봇은 끌 때 있던 곳에 그대로 있으므로 자리까지 이어받는다 (`map_and_pose`).

`map.json` 형식 (지도를 열거나 저장할 때, 그리고 로봇이 5 cm 나 3° 넘게 움직일 때 `map_catalog` 가 고쳐 쓴다):

```json
{"map":"recycling_facility","pose":{"x":0.52,"y":0.75,"yaw":-0.57,"frame":"map"},"pose_source":"tracked","updated":"2026-12-07 07:20:09"}
```

## 열기 · 저장 (서비스)

`map_catalog` 노드 (srf-map) 가 이 폴더를 맡는다. 웹 viz 의 지도 편집기 (srf-nav) 와 미션 패널 (`viz/web/www/plugins/mission.js`) 이 이 서비스를 부른다.

| 서비스 | 하는 일 |
|---|---|
| `map_catalog/load_map` | 폴더의 `map.yaml` 을 열고, 자리 찾기를 `localization` 으로 바꾸고, `markers.yaml` 을 `map_marker` 에 올리고, `role: start` 마커를 `initialpose` 로 알린다 |
| `map_catalog/save_map` | 지금 지도를 `map.yaml` · `map.pgm` 으로, 지금 마커와 구역을 `markers.yaml` 로 저장한다. 이름이 비면 `map_YYYYMMDD_HHMMSS` 가 된다 |
| `map_catalog/delete_map` · `unload_map` | 지우기 · 내리기 |
| `map_catalog/get_map_image` · `put_map_image` | 지도 그림 주고받기 (지도 고치기) |
| `map_catalog/set_slam_mode` | SLAM 모드 바꾸기 |

토픽: `map_list` (폴더 목록) · `map_name` (지금 지도) · `map_status` (상태 글).

## 기본 지도 `recycling_facility`

시뮬레이터 미로 (2.4 × 2.0 m, srf-simulator `srf_simulator/worlds/recycling_facility_world.hpp` 의 `RecyclingFacilityLayout`) 의 지도.

- 해상도 0.05 m, 68 × 60 칸, 원점 (−0.5, −0.5) → 미로 둘레 0.5 m 까지 담는다.
- 시뮬레이터의 정답 지도 (`simulator/world/recycling_world.cpp` 의 `RecyclingWorld::truth_map()`) 와 같은 규칙:
  - **안 움직이는 것** — 벽, 기둥, 수거함 벽 — 만 벽으로 칠한다. 조금이라도 겹치면 그 칸을 칠해서, 칸 (5 cm) 보다 얇은 벽 판 (1.2 cm) 도 빠지지 않는다.
  - 높이 5 cm 이하 (수거함 입구의 2.5 cm 턱) 는 칠하지 않는다. 라이다 (높이 12.2 cm) 도 못 보기 때문이다.
  - 종이 상자 장애물과 물품은 장면마다 자리가 바뀌므로 뺀다.
  - 미로 안은 빈 곳, 밖은 모름.

### 마커 (`markers:`)

| 이름 | kind | 자리 (m) | 뜻 · 쓰는 곳 |
|---|---|---|---|
| `robot_home` | `home` | (0.55, 0.55), 0° | 출발 자리 (`role: start`). 지도를 열 때 `initialpose` 로 쓰고, "처음 위치로" 명령의 목표다 (`engine/nodes/mission/mission_manager_node.cpp`) |
| `search_1` ~ `search_13` | `search` | 미로 곳곳 | 탐색 지점. 미션은 `search_11` → `search_12` → `search_13` 을 들른다 (`engine/nodes/mission/skills/recycle.cpp`) |
| `bin_30_approach` | `approach` | (1.85, 0.5), 90° | 캔 수거함 앞에 설 자리 (`role: bin_approach`, `tag: 30`, `category: can`) |
| `bin_31_approach` | `approach` | (1.85, 1.0), 180° | 페트 수거함 앞 (`tag: 31`, `category: pet`) |
| `bin_32_approach` | `approach` | (1.85, 1.5), 180° | 종이 수거함 앞 (`tag: 32`, `category: paper`) |

미션은 물품을 넣으러 갈 때 `role: bin_approach` 와 `category` 로 `approach` 마커를 찾는다 (`mission_manager_node.cpp` 의 `deliver`).

### 구역 (`zones:`)

| 이름 | kind | 모양 | 뜻 · 쓰는 곳 |
|---|---|---|---|
| `cell_*` (지금 이 지도에는 없다) | `cell` | 상자 | 칸 단위로 길을 낸다 (`engine/nodes/nav/nav_cell_planner_node.cpp`). 지도에 칸이 있으면, 검출기는 어느 칸에도 (25 cm 여유까지) 안 드는 물체를 벽 너머의 것으로 보고 버린다 (`object-detector/object_detector_node.cpp`) |
| `gate_*` (지금 이 지도에는 없다) | `gate` | 선 (점 둘) | 이웃한 칸 사이의 통로; 한 칸에서 다음 칸으로 갈 때 넘는 선 (`nav_cell_planner_node.cpp`) |
| `bin_30` · `bin_31` · `bin_32` | `bin` | 상자 0.19 × 0.24 × 0.25 m, 가운데 (2.2, y, 0.125) | 수거함 자리 (`tag`, `category`). 미션은 넣을 자리와 높이 (`deliver`) 에, 검출기는 수거함을 알아보는 데 쓴다 |

## `markers.yaml` 형식

```yaml
markers:
  - name: bin_30_approach
    kind: approach
    frame_id: map
    position: [1.85, 0.5, 0]
    orientation: [0, 0, 0.7071067812, 0.7071067812]   # 쿼터니언 x, y, z, w (yaw 90°)
    properties: {role: bin_approach, tag: 30, category: can}
zones:
  - name: cell_1
    kind: cell
    frame_id: map
    shape: box                          # box: position · orientation · size 로 정한다
    position: [0.41, 0.3333, 0]
    orientation: [0, 0, 0, 1]
    size: [0.82, 0.6667, 0]
  - name: gate_1
    kind: gate
    frame_id: map
    shape: path                         # path: 다각형의 점들 (gate 는 둘)
    polygon: [[0.444, 1.558], [0.447, 1.142]]
```

단위는 m 와 rad. `properties` 는 문자열 키와 값이다.

## 정답 지도 다시 만들기

```
./build.sh simulator
$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_snapshot --export-map DIR   # 빌드 폴더: mac build-mac/, Linux build/ (paths.sh)
```

`simulator/tools/snapshot.cpp` 가 `truth_map()` 을 `DIR/map.yaml` · `DIR/map.pgm` 으로 쓰고, **빈** `DIR/markers.yaml` 을 쓴다.
`recycling_facility` 로 바로 내보내면 마커와 구역이 지워지니, 다른 폴더로 내보낸 뒤 그림만 복사한다.

## 다른 지도 폴더

| 폴더 | 크기 | 메모 |
|---|---|---|
| `map_20261120_*` · `map_20261123_*` | 91×128 ~ 365×319 칸 (0.05 m) | 마커 없음 |
| `s-1` · `ss-1` | 그 폴더의 `map.yaml` | 뒤에 만든, 마커가 있는 지도 (`ss-1` 에는 3D 표면 `surface.ply` 도 있다) |
| `map_20261129_190536` · `map_20261129_231544` | 500×300 칸 (25 × 15 m), 원점 (−0.5, −0.5) | 마커가 있지만 지금 미로에 없는 자리 이름이다 |

`map_…` 폴더는 크기가 지금 미로 (2.4 × 2.0 m) 와 달라 기본으로 쓰지 않는다. `--map` 으로 골랐을 때만 열린다.
