[English](README.md) · 한국어

# points-map-surface — 스캔과 점구름으로 2D · 3D 지도

시뮬레이터 속 로봇이 2D 라이다 (`scan`) 와 깊이 카메라 · 3D 라이다의 점구름으로 2D 지도와 3D 지도 (`map_surface`) 를 함께 만들고, 그 지도 위에서 주행한다. 로봇마다 App 하나, 포트 하나. 실물 로봇용 앱은 없다 — engine 은 실기와 같은 드라이버 노드를 쓴다.

## 흐름
```mermaid
flowchart LR
  cam["카메라"] --> rec["3D 재구성"]
  lds["2D 라이다"] -->|scan| carto["cartographer"]
  rec -->|points| carto
  odom["바퀴 · IMU<br/>(EKF)"] -->|odom| carto
  carto -->|map| nav["주행<br/>(srf-nav)"]
  nav -->|cmd_vel| odom
  carto -->|map| viz["웹 Viz"]
  rec -->|map_surface| viz
```

![웹 뷰어의 3D 탭: 시뮬레이션 마을 위에 뜬 드론과, 드론의 깊이 카메라가 본 길 · 횡단보도 · 벽돌집을 색 점으로 그린 3D 지도](docs/images/drone-town-3d.jpg)

*`--robots drone1:drone --world town`: 드론의 깊이 카메라만으로 만드는 3D 지도 (시뮬레이션, 출발 자리).*

## 돌리기
```bash
./run-simulator-vizweb.sh                         # 시뮬레이터 창 + 웹 → http://localhost:8080/
./run-simulator-vizweb.sh --robot drone-lidar     # 드론이면 웹 조종도 드론용
./run-simulator.sh --world arena                  # 시뮬레이터만 (포트 9000)
./run-simulator.sh --robots "t1:turtlebot,t2:turtlebot@1.5;0;3.14,d1:drone@0;1.5"   # 이름:종류@x;y;yaw. 포트 9000, 9001, …
./run-viz-web.sh                                  # 웹만. SERVER=호스트:포트 WEB_PORT=8080, 드론은 --drone
./tests/sim.sh                                          # 창 없이 자동 확인 (아래)
./stop-simulator.sh ; ./stop-viz-web.sh
./run-tests.sh                                   # ctest
./build.sh [simulator|viz-web|tests|all]          # JOBS=N 병렬 수
```
켜면 바로 지도를 만든다: 몰면 자란다. 지도 패널에서 저장하면 `artifacts/maps` 에 `map.yaml` · `map.pgm` · `surface.ply` (`MAPS=폴더` 로 바꾼다. 로봇이 여러 대여도 같은 폴더라 이름을 다르게 준다).

## 로봇 (`--robot`)
| 종류 | 센서 | 2D 지도에 쓰는 것 |
|---|---|---|
| `turtlebot` (기본) | 2D 라이다 + 앞 카메라 | scan + points |
| `turtlebot-camera` | 앞 카메라 | points (collision_monitor 없음) |
| `turtlebot-manipulator` | 2D 라이다 + 손목 카메라 (팔 슬라이더) | scan + points |
| `drone` | 아래로 숙인 카메라 | points |
| `drone-lidar` | 3D 라이다 (`lidar/points`) + 카메라 | lidar/points |

## 옵션
| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--world room\|town\|arena\|파일.yaml` | room (드론만이면 town) | `configs/worlds` 의 월드 파일: 물건 · 로봇 · 출발 자리 (`srf_simulator_editor 파일.yaml --package points_map_surface_description=engine/description/points_map_surface_description` 로 고친다). 벽돌 방 5 × 4 m · 마을 12 × 12 m · 아크릴 미로 4.8 × 4.4 m |
| `--altitude` | 0.3 (town 은 1.0) | 드론이 뜨는 높이 (m) |
| `--points-topic` | 로봇마다 | cartographer 의 점구름 입력. `""` 면 라이다만 (견줄 때) |
| `--points-min-height` · `--points-max-height` | 0.05 · 0.5 (town 의 드론 0.2 · 3.0) | 2D 지도의 장애물이 되는 높이 구간 (m) |
| `--seed` · `--no-noise` | 42 · 잡음 켬 | 센서 잡음 |
| `--speed` | 1 | 배속 |
| `--headless` · `--screenshot F.png` | – | 창 없이 · 창을 그림으로 |

## 자동 확인 (`./tests/sim.sh`)
시뮬레이터를 띄우고 다른 프로세스로 붙어 실기처럼 몬다. 보는 것: points · map_surface · map 이 흐르는지, 움직인 거리 · 각도가 참값과 5 cm · 3° 안인지, 지도 저장 · 내리기 · 다시 읽기, `navigate_to_pose` 가 목표 0.3 m 안에 서는지, 드론은 높이를 20 cm 안으로 지키는지.
`SIM_ROBOT=drone-lidar ./tests/sim.sh` 로 다른 로봇, `POINTS_TOPIC= ./tests/sim.sh` 로 라이다만, `KEEP=1` 이면 지도를 남긴다.

## 짜임
engine/ (드라이버 노드 + 로봇 스택, 로봇 설명) · simulator/ (월드 · 로봇마다 파일 하나 · 3D 라이다) · viz/web/ · configs/ (웹 설정, 그리퍼 가리개) · tests/points_map_surface.cpp (ctest) · tests/sim_check.cpp (자동 확인).

## 잰 값
2026-12-23, 노트북, 만든 스캔 · 점구름, ctest 한 번: 2 개 통과, 9.4 초 (스캔 + 점으로, 그리고 점만으로 지도를 만들고 자리를 지킨다).
`./tests/sim.sh` 의 결과와 로봇마다의 지도 오차는 남긴 기록이 없어 비워 둔다. 실물 로봇에서는 안 쟀다.
