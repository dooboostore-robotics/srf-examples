[English](README.md) · 한국어

# twin — 로봇과 그 세상을 재고, 시뮬레이터에서 돌린다

프로그램이 넷이다. `twin-meter` 는 켜져 있는 로봇에 네트워크로 붙는다. 그것이 진짜인지 시뮬인지는 모른다.

| 명령 | 하는 일 |
|---|---|
| `./run-simulator-twin-meter.sh` | 로봇 노릇을 하는 시뮬레이터와 twin-meter: 창 두 개 |
| `./run-simulator.sh` | 시뮬레이터만 (`configs/worlds/room.yaml`) |
| `./run-simulator.sh --measured last` | twin-meter 가 가장 나중에 잰 세상과 몸. 다른 것은 `--measured 날짜_시각` |
| `./run-real.sh` | 로봇에서: OpenCR · LDS-03 · RealSense (`librealsense2` 가 있어야 한다) |
| `./run-twin-meter.sh real 로봇:9000` | 그 로봇에 붙는 twin-meter |
| `./run-viz-web.sh` | 웹 화면 |

## 시뮬레이터 창에서 손으로 하기

"손으로 하기" 탭: 바닥에 줄자를 긋고 (`M`), 상자를 끌어 그 끝에 놓고, 로봇을 끌어 옮기고, 단추 넷이나 고리로 기울인다. 기울이기 전에 사방이 1 m 넘게 빈 평평한 곳으로 옮긴다: 라이다가 바닥을 봐야 한다.

## 남기는 것

`artifacts/twin-meter/<날짜_시각>/`: `world/world.yaml`, `maps/`, `surface.ply`, `guide.yaml` (잰 값), `robot.urdf`. 집이나 사무실 안이 담기니 git 에 올리지 않는다.

## 지금 어디까지

16 단계를 시뮬레이터로만 해 봤다. 진짜 로봇으로는 아직이다. 네트워크는 열려 있다 (`configs/` 의 `security: false`): 믿을 수 있는 네트워크에서만 쓴다. 아이폰은 아직 안 된다 (라이다 scan 이 없다). 잰 세상은 카메라가 안 본 곳에 구멍이 있고, 먼 벽이 두 겹으로 나올 때가 있다. 잰 최고 속도와 지연은 시뮬 로봇에 넣지 않는다.
