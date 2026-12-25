[English](README.md) · 한국어

# arm-planning

책상 위 물건 사이로 팔을 뻗는 채점. 손목 D435 (시뮬 깊이) 로 만든 3D 지도로 길을 찾고, MuJoCo 에서 실제로 움직여 닿은 횟수를 센다. 라이브러리는 `libs/` 만 쓴다. ctest 가 아니다: 재고 싶을 때 손으로 돌린다.

## 흐름

```mermaid
flowchart LR
    S["장면 (seed)<br/>상자 · 캔<br/>3–6 개"] --> L["다가가며<br/>둘러보기"]
    L -- "깊이" --> M["3D 지도<br/>TsdfMap"]
    M --> P["계획<br/>now · sim<br/>· real"]
    P --> R["MuJoCo 에서<br/>움직인다"]
    R --> O["닿음 · 도착<br/>거절 · ms"]
```

![같은 책상 · 같은 목표 (시뮬, seed 18): 위는 now 가 상자를 쳐서 넘어뜨리고, 아래는 sim 이 3D 지도로 계획해 상자를 안 건드리고 뻗는다](docs/images/weave.jpg)

## 돌리기

```bash
cmake -S tests -B tests/build -DCMAKE_BUILD_TYPE=Release && cmake --build tests/build -j$(nproc) --target arm_planning_trial
d=examples/recycling-ws/engine/description/srf_recycling_ws_description r=libs/srf-simulator/data/robots/robotis
tests/build/arm-planning/arm_planning_trial --urdf $d/urdf/turtlebot3_manipulation.urdf --srdf $d/srdf/turtlebot3_manipulation.srdf \
  --packages srf_recycling_ws_description=$d,turtlebot3_description=$r/turtlebot3_description,open_manipulator_x_description=$r/open_manipulator_x_description \
  --from 3000 --scenes 4
```

방 · 책상 · 로봇은 `configs/worlds/desk.yaml` 에 있다. 책상 위의 상자 · 캔과 책상 높이는 seed 마다 다르다 (`trial.cpp`). 채점이 책상의 자리와 크기를 알고 있어, 파일이 그것과 다르면 멈춘다.

| 옵션 | 하는 일 |
|---|---|
| `--from` · `--scenes` · `--goals` | 첫 seed (1000) · 장면 수 (10) · 장면마다 목표 수 (4) |
| `--device` | 지도를 셈하는 곳 (`cpu`) |
| `--approach` | 다가오는 거리. 0 = 켠 자리에서 바로 둘러본다 |
| `--why` · `--self` · `--pieces` · `--grasp [--floor]` | 표 대신 까닭을 가른다: 막은 칸 · 제 몸 · 버린 조각 · 물건 쥐기 |
| `--nodes configs/sim.yaml` | 표 대신 노드 그대로 한 번 (서비스 · 액션) |
| `--shots DIR` | 그림을 남긴다 |

방법 · 기준 · 어떤 seed 를 언제 봤는지는 [trial.cpp](trial.cpp) 의 머리 주석이 정본이다. seed 1–20 은 시범이고, 표에 한 번 쓴 seed 는 고칠 때 보지 않는다.

## 설정

앱도 이 파일을 본보기로 쓴다. 자동으로 고르지 않는다.

| 파일 | 무엇 |
|---|---|
| [configs/arm.yaml](configs/arm.yaml) | 같이 쓰는 값. 바로 쓰지 않는다 |
| [configs/sim.yaml](configs/sim.yaml) | 시뮬: 떠 있는 작은 조각 (10 칸 미만) 을 버린다 |
| [configs/real.yaml](configs/real.yaml) | 진짜: 조각을 안 버린다. 진짜 팔에서는 아직 안 돌렸다 |

## 잰 값

노트북의 시뮬, seed 3000–3107 (장면 108 개, 목표 379 개), 2026-12-23. **진짜 로봇에서는 아직 안 쟀다.**

| 방법 | 닿지 않고 도착 | 물체 / 제 몸에 닿음 | 거절 | 계획 시간, 중앙 |
|---|---|---|---|---|
| `now`: 지도 없이 곧게 | 350 / 379 | 14 / 15 | 0 | 0.4 ms |
| `sim`: 3D 지도, 둘러본 뒤 | 326 / 379 | 0 / 0 | 53 | 254 ms (95 % 는 648 ms 안) |
| 못 본 곳을 막힘으로 두면 | 0 / 379 | 0 / 0 | 379 | — |

지금 설정 (`real` 도 지나온 곳을 빈 것으로 본다) 의 표 4000–4107, 물건 쥐기, 궤적 최적화는 재는 중이다.

## 재는 도구

| 프로그램 | 무엇 |
|---|---|
| `arm_planning_unseen` | 못 본 곳의 비율 (시뮬 깊이) |
| `arm_planning_relax` · [measure/relax.py](measure/relax.py) | 못 본 곳을 얼마나 풀어도 되나 |
| `arm_planning_false_carve` | 먼 가짜 깊이가 가까운 물체를 지도에서 깎는 빈도 (실물 D435 녹화) |
| [measure/self_gap.py](measure/self_gap.py) | 메시에서 잰 제 몸 틈 |
