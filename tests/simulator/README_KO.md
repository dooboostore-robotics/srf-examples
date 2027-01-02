[English](README.md) · 한국어

# simulator — 시뮬레이터를 고칠 때 보는 시험

`libs/srf-simulator` 를 고친 뒤 몸 · 월드 · 물리가 그대로인지 본다. 장면 (월드 + 로봇 + 시간별 명령 + 판정) 은 `scenarios.hpp` 한 곳에만 있고, 같은 것을 창 없이 빠르게 (ctest) 도 창에서 실시간으로도 돌린다.
로봇 스택 (주행 · SLAM) 은 여기 없다: [points-map-surface](../../examples/points-map-surface/README_KO.md) · [rgbd-slam](../../examples/rgbd-slam/README_KO.md).

## 흐름
```mermaid
flowchart LR
  sc["scenarios.hpp<br/>월드 · 로봇<br/>· 명령"] --> ct["ctest<br/>창 없이<br/>빠르게"]
  sc --> win["창<br/>실시간"]
  ct --> v["판정<br/>자리 · 기울기<br/>· 관절"]
  win --> v
  v -->|통과| ok["ok<br/>(코드 0)"]
  v -->|아니면| bad["FAIL + 까닭<br/>(코드 1)"]
```

![시뮬레이터 창: 바퀴 달린 몸 위에 팔 셋이 선 이동 매니퓰레이터, 오른쪽에 주행 단추와 팔 관절 슬라이더](docs/images/mobile-manipulator.png)

*`mobile_stand` 를 창으로 본 모습. 오른쪽 탭에서 팔을 직접 움직인다.*

## 돌리기
```bash
../run.sh simulator                      # 전부, 창 없이 (ctest)
./run-simulator.sh                       # 시나리오 목록
./run-simulator.sh drone_walls           # 창에서 하나. 끝나면 판정하고 닫는다
./run-simulator.sh mobile_arm --hold     # 끝나도 창을 두고 직접 몬다
./run-simulator.sh office_stand --headless --speed 5
./run-simulator.sh mobile_stand --screenshot a.png --shot-after 3
./build.sh [tests|window|urdf|all]       # JOBS=N 병렬 수
```
모르는 이름이면 코드 2. 창은 Qt6 OpenGLWidgets 가 있어야 빌드된다 (없으면 ctest 만).

창에서: W/A/S/D 몰기, Q/Z 빠르기, Ctrl+끌기 물건 옮기기 (+Shift 들기, +Alt 돌리기). 이동 매니퓰레이터면 오른쪽 탭에 카메라 셋과 팔 조종.

## 시나리오
| 이름 | 초 | 보는 것 |
|---|---|---|
| `drone_walls` | 9 | 드론이 낮은 턱 (10 cm) 은 넘고 높은 벽 앞에서 선다 |
| `turtlebot_wall` | 8 | 터틀봇이 벽을 뚫지 않고 옆으로 새지 않는다 |
| `office_stand` | 5 | `office.yaml` (30 × 18 m) 에서 이동 매니퓰레이터가 넘어지지 않는다 |
| `coworking_stand` | 5 | `coworking.yaml` (22 × 14 m) 에서 같은 것 |
| `mobile_stand` | 5 | 팔마다 6 축, IMU 가 조용한지, 카메라가 앞을 보고 손가락이 안 보이는지 |
| `mobile_arm` | 5 | 팔 · 그리퍼가 목표대로 간다 |
| `mobile_drive` | 6 | 0.5 m/s 로 가고 제자리에서 돈다 |

ctest 는 셋을 더 본다: 생성한 URDF 의 카메라 자리가 몸과 같은지, 코워킹 사무실의 물건이 가만히 있는지, 물건을 가구 속으로 끌어도 튀지 않는지.
시나리오의 월드 (물건 · 로봇 · 출발 자리) 는 `configs/simulator/worlds/<시나리오>.yaml` 이다. 손으로 또는 `srf_simulator_editor 파일.yaml` 로 고치고, `--world 파일.yaml` 로 다른 것을 넣어 볼 수 있다. 새 시나리오 = 월드 파일 하나 + `scenarios.hpp` 의 `all()` 한 칸. 양쪽에 다 나온다.

## 이동 매니퓰레이터
`simulator/robots/mobile_manipulator/` — 바퀴 몸통 + UR5e 하나 (`arm_`, D435) + UR3e 둘 (`left_` · `right_`, D405). 코드로 쌓은 몸이 진실이고, `artifacts/urdf/mobile_manipulator.urdf` 는 거기서 뽑은 것이다. 몸을 고치면 `./build.sh urdf` 뒤 `../build/simulator/generate_mobile_manipulator_urdf` 로 다시 뽑는다 — 안 하면 ctest 가 차이를 말한다.

사무실에 무엇이 있어야 진짜 같은지: [office-realism](docs/office-realism_KO.md).

## 잰 값
2026-12-23, 노트북, 시뮬레이션, ctest 한 번. 시나리오 7 개와 나머지 시험 3 개 통과, 16 초. 로봇 (라즈베리파이) 에서는 안 돌렸다.

| 무엇 | 잰 값 | 한계 |
|---|---|---|
| URDF 와 몸의 카메라 자리 차이 | 0.2 mm · 0.01° | 10 mm · 1.1° |
| 코워킹 사무실 물건이 처음 1 초에 움직인 거리 (씨 7) | 2.5 mm (모니터가 내려앉는다) | 20 mm |
| 그 뒤 2 초 | 0.0 mm | 2 mm |
