[English](README.md) · 한국어

# multi-control-ws

**로봇 여럿, 화면 하나.** 웹 화면 하나에서 로봇들을 몰고, 지도를 나누고, 갈 곳으로 보낸다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-examples).

![벽이 있는 경기장 하나를 함께 도는 작은 로봇 넷](docs/images/front/hero.gif)

*한 경기장을 도는 로봇 넷. 시뮬레이션이고 2.4배 빠르게 틀었다.*

| 모두 같은 지도에서 | 차례를 지킨다 | 여기서 시작한다 |
|---|---|---|
| 한 로봇의 지도를 다른 로봇에 복사하면 모두 같은 지도 위에 선다. | 서버가 갈 곳을 나눠 주고, 함께 쓰는 길목은 한 대씩 지나게 한다. 얼마나 늦었는지는 [잰 값](#잰-값)에 있다. | [켜기](#켜기)대로 시뮬레이터 하나에 로봇 둘을 넣는다. 진짜 로봇에서 잰 값은 아직 없다. |

## 무엇이 들어 있나

로봇 여러 대 (지금은 2대) 를 노트북의 viz-web (서버) 하나로 조종하는 ws. 짜임은 recycling-ws · points-map-surface 와 같다 (`engine/` · `simulator/` · `viz/web` · 실행 스크립트).

- **로봇 이름 = 앱 이름 = 호스트명** (`$HOSTNAME`, 겹치면 `SRF_ROBOT_NAME` / `--name`). 토픽 이름은 그대로고, viz 가 앱 이름으로 구독 · 명령을 가린다 (`net::app_named`).
- 로봇이 viz 서버로 붙어 간다 (`SRF_VIZ_SERVER=<PC>:9100`, 로봇의 `run.sh`). 로봇 쪽은 9000 으로도 기다린다.

## 흐름

```mermaid
flowchart LR
    U["브라우저<br/>휴대폰"] -- ":8080" --> V["중앙 서버<br/>viz-web :9100"]
    A["로봇 1<br/>App"] -- "붙어 온다" --> V
    B["로봇 2<br/>App"] -- "붙어 온다" --> V
    V -- "고른 로봇에게만<br/>명령" --> A
    V -. "지도 복사" .-> B
    V --- F["배차 · 교통<br/>fleet"]
```

로봇끼리는 이어지지 않고, 중앙 서버도 한 로봇의 토픽을 다른 로봇에 넘기지 않는다 (`relay = false`).

## 켜기

```
./run-simulators.sh        # 시뮬레이터 하나에 robot1 :9000 · robot2 :9001 (월드 하나, 창: `configs/worlds/room.yaml`) — 다른 로봇은 ROBOTS="t1:turtlebot,d1:drone@0;1.5" PORT0=9200 로 바꾼다, --headless 면 창 없이
./run-viz-web.sh           # http://localhost:8080/  (로봇 접속 :9100). 휴대폰에서도 보려면 BIND=0.0.0.0 ./run-viz-web.sh → 터미널에 나온 주소와 PIN 6 자리
SERVERS="127.0.0.1:9000 127.0.0.1:9001" ./run-viz-qt.sh    # 데스크톱 (Qt), 터미널은 ./run-viz-tui.sh: 로봇에 바로 붙는다
./stop-simulator.sh
```

![시뮬레이터 창: 팔 달린 로봇과 카메라 달린 로봇이 한 방에](docs/images/simulator.jpg)

시뮬레이터를 직접 띄울 때: 로봇 목록 (`이름:종류[@x;y;yaw]`, 쉼표로) 을 주면 **월드 하나에 여러 대**가 들어간다. 로봇마다 App 이 하나씩 (앱 이름 = 로봇 이름, 포트는 `--port` 부터 하나씩) — viz 에는 실기 여러 대처럼 보이고, 로봇끼리 부딪히고 서로의 라이다 · 카메라에 보인다.

```
SRF_VIZ_SERVER=127.0.0.1:9100 ./build/multi_control_simulator --robots "t1:turtlebot,t2:turtlebot-manipulator@1.5;0;3.14,d1:drone@0;1.5" --port 9000
```

진실 화면 위쪽 메뉴에서 로봇을 고르면 따라가기 (F) · 라이다 점 (L) · 키보드 조종 (WASD, 드론은 U/O · I/K) 이 그 로봇으로 간다. 오른쪽 탭 = 로봇마다 카메라 (`D435 <이름>`) · 팔.
종류: `turtlebot` · `turtlebot-camera` · `turtlebot-manipulator` · `drone` · `drone-lidar`. 로봇 하나는 예전처럼 `--robot 종류 --name 이름` 도 된다.

**월드 파일**: `configs/worlds/room.yaml` · `arena.yaml` · `town.yaml` 에 월드의 물건과 로봇, 출발 자리가 있다. `--robots` 를 안 주면 파일의 로봇을 쓴다 (`room` 은 robot1 · robot2). 이 파일을 고쳐 저장하고 다시 켜면 그대로 나온다: 손으로, 또는 화면에서 끌어 옮기는 편집기로 (`srf-simulator` 를 지으면 나온다).

```bash
srf_simulator_editor configs/worlds/room.yaml --package multi_control_description=engine/description/multi_control_description
```

`--world room|town|arena|파일.yaml` (기본 room, `--robots` 가 드론만이면 town, arena = 레슨 20 · 21 경기장) · `--port` · `--artifacts` (기본 `artifacts` — 로봇마다 그 아래 `<이름>/`, 지도는 `<이름>/maps`. viz 중앙 서버 (App 이름 `viz`) 는 `artifacts/viz`).

### 폰 · 라즈베리파이 카메라 달기 (시뮬레이터)

`--config configs/app-devices.yaml` 을 주면 로봇마다 장치를 더 단다. 안 주면 아무것도 안 단다. 어느 로봇에 무엇을 달지는 [configs/simulator_devices.yaml](configs/simulator_devices.yaml) 에 적는다 (본보기: robot1 = 아이폰 + picam, robot2 = 안드로이드).

```
./run-simulators.sh --config configs/app-devices.yaml
```

- 가짜 폰이 앱과 같은 프로토콜로 보내고, 진짜 드라이버 노드 (iphone-srf `sensor_stream` · android-srf `sensor_server`) 가 받아 `imu/data` 를 낸다. picam 은 `camera/image_raw/compressed`. 폰의 각도는 고정 TF `phone_link`.
- 폰의 IMU 는 EKF 에 아직 안 넣는다 (OpenCR 의 `imu` 가 들어간다).
- 웹 · Qt 는 iPhone · Android · Picam 의 메인 탭 (실시간 그래프 · 영상) 과 오른쪽 패널 (상태 · 설정), 터미널은 `y` · `x` · `e` 에서 값을 보고 토픽마다 켜고 끈다. 폰의 위치 (`gps/fix`) 는 켜야 나온다. 없는 장치는 LDS-03 처럼 "no data" 로 보인다.
- 실기 로봇 (recycling-ws 엔진) 에는 아직 안 들어갔다.

## 열쇠

지금은 개발 중이라 꺼 두었다 (app.yaml 의 `network.security: false`, 시뮬레이터는 `--security off`): 누구나 붙는다. 로봇과 viz 가 같은 값이어야 서로 붙는다. 안 적어도 꺼짐이다. 켜면 (`true`) 아래처럼 한다.

App 마다 열쇠 한 쌍을 가진다. 보안을 켠 App 은 `network.clients` 목록의 이름과 공개키로 확인된 것만 처리한다 (토픽 · 구독 · 서비스 · 액션 · 파라미터, 다른 App 을 거쳐 와도). 목록이 비면 아무도 못 붙는다. 연결은 암호화한다.

- 만들기 (그 기계에서): `mkdir -p secrets && srf key new secrets/pak.key` → 나온 공개키 (`mC4v…8Xs=`) 를 상대의 설정에 적는다. 비밀키 파일은 옮기지 않는다. `deploy-pi.sh` 가 PC 의 설정 폴더를 로봇에 올리므로 거기에 두지 않는다.
- viz (`artifacts/viz/configs/app.yaml`): `secret_key_file`, 붙어 올 로봇의 목록 `clients`, 그 로봇에 명령할 때 쓸 공개키 `apps`. 파일에 주석으로 본보기가 있다.
- 로봇 (`artifacts/<로봇>/configs/app.yaml`): `secret_key_file`, `clients` 에 viz 와 PC 의 공개키, `servers` 에 `{host: <PC>, port: 9100, public_key: <viz 의 공개키>}` (run.sh 의 `SRF_VIZ_SERVER` 와 같은 주소면 연결은 하나다).
- 아직 막지 못하는 것: 가운데 App 이 카메라 영상 · 점 구름의 내용을 보거나 바꾸는 것. [자세히](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md#5-보안)

## 실기 로봇 설정

로봇 엔진 (recycling-ws `srf_recycling_ws_real`, `./deploy-pi.sh <로봇>` 이 올린다) 는 로봇의 `run.sh` 가 `--config artifacts/<로봇>/configs/app.yaml` 로 넘긴 파일을 읽는다 (`srf_engine::AppConfig::load` — 엔진이 스스로 찾지 않는다). app.yaml 은 설정 파일 목록이다 (`configs: {realsense: ./realsense.yaml}`, 경로는 app.yaml 기준). 엔진은 `app.config("realsense")` 로 그 파일을 읽어 카메라 값으로 쓴다. 공통값 (424x240 · 30 fps · 10 Hz 발행 …) 은 `configs/realsense.yaml` 에 있고, 로봇 파일은 `extends: ../../../configs/realsense.yaml` 로 받아 시리얼만 둔다. 명령줄 `--camera-*` · 환경 변수가 파일보다 세다. app.yaml 의 `packages` 는 cartographer 자기 몸 거르기의 `package://` 메시 자리다. PC 의 viz (`run-viz-web.sh` · `run-viz-qt.sh`) 는 `--config artifacts/viz/configs/app.yaml` 로 로봇 URDF 메시를 찾는다 (웹: `/package/<패키지>/<경로>`). turtle11 은 카메라가 없어 설정이 없다.

## viz 에서 보이는 것

명령을 받을 로봇은 화면 오른쪽 위 **대상** 한 곳에서 고른다. ☑ 대상 = 텔레옵 · 정지 · SLAM · 지도 load 를 같이 받는 로봇들, ★ 기준 = 화면 · 따라가기 · 목표 · 지도 저장이 가는 한 대.

![2D 지도: 로봇 네 대가 한 지도 위에서 미션 중. App 표 · 바닥 지도 · 관제 패널](docs/images/multi-2d.png)

| 어디 | 무엇 |
|---|---|
| **Apps** 탭 (srf-viz) | 모든 App "이름#id" · 연결 · 지연 · 열쇠로 확인했나 (`키 확인` / `누구나`), `앱 찾기`. 로봇마다 `대상` · `★ 기준` · `2D` / `3D` · `그리기`. App 을 누르면 토픽 · 서비스 |
| **2D 지도** · **3D 지도** 탭 (왼쪽 아래) | **App 표**: 행 = 로봇 (맨 위 "모두"), 열 = TF · Scan · Points · 모델 · Plan · Local · Trail · 마커. 이름 밑 = 그 로봇이 지금 보는 지도 |
| 2D 지도 · 3D 지도 (오른쪽 아래) | **바닥 지도**: 지도 하나만 골라 그 위에 켠 로봇들을 겹쳐 본다. "공통" = 같은 지도 (origin · id 같음) 를 가진 로봇들을 한 줄로 묶음 |
| **SLAM** 패널 | 대상 모두의 SLAM 켜기 · 끄기 · 상태 · 적용된 구성 · 충돌 감시 |
| **지도** 패널 | 지도 불러오기 · 내려놓기 · 저장 · 삭제. 기준 로봇의 지도 목록 (`이름 · origin/id`). `다른 로봇에서 지도 복사해 오기` → 팝업 |
| **지도 마커 · 구역** 패널 | 기준 로봇의 마커 · 구역 (찍기 · 편집 · 저장). 2D · 3D 에는 로봇마다 자기 것이 그려진다 |
| **Teleop** 패널 | 대상 모두에게 같은 명령. 전체 정지는 붙은 모든 로봇에게 |
| **관제 · 미션** 패널 (웹 · Qt) | 배차와 교통 ([아래](#미션-배차와-교통)) |
| **RTS** 패널 · **무리** 패널 | 2D 지도에서 여러 로봇을 골라 오른쪽 클릭으로 보낸다 ([아래](#여러-로봇-몰기-rts)) |

![3D 지도: 같은 미션, 로봇마다 쌓은 3D 면과 길](docs/images/multi-3d.png)

- **바닥 지도 고르기**: 그 지도를 불러와 쓰는 로봇이 있으면 그 로봇의 지도 (live) 를, 아무도 안 쓰면 저장된 지도 (`map.pgm`) 를 받아 와 그린다 (2D 칸만).
- 고른 것 (대상 · 표의 칸 · 바닥 지도 · 카메라) 은 모두 주소에 남는다: 새로고침하거나 그 주소를 다른 브라우저에서 열어도 같은 화면이다.

### 지도 복사와 지도 id

![다른 로봇의 지도를 복사해 오기](docs/images/map-copy.png)

- 지도마다 **origin** 과 **id** 가 있다 (`map.id`). 처음 만들 때 `origin = id`; 복사본은 origin 을 이어 받고, 지도를 고치거나 다시 저장하면 id 만 새로 바뀐다. origin · id 가 모두 같은 지도는 "같은 지도"로 묶인다.
- PC 의 viz 가 한 로봇에서 파일을 읽어 (`get_map_file`) 다른 로봇에 쓴다 (`put_map_file`).
- 복사본을 쓰려면 `복사하고 쓰기` (복사 후 load → localization) 또는 `복사만` 후 목록에서 load.

### 여러 로봇 몰기 (RTS)

2D 지도 위의 `RTS` 를 켠다. 로봇들이 같은 지도 위에 있어야 한다.

| 마우스 · 키 | 하는 일 |
|---|---|
| 왼쪽 클릭 · 왼쪽 끌기 | 로봇 고르기 · 상자 안의 로봇들 (Shift = 더하기 · 빼기) |
| 오른쪽 클릭 · 오른쪽 끌기 | 고른 로봇들이 그 점 둘레의 지도 빈 칸에 0.6 m 간격으로 모인다 · 끌면 바라볼 방향 |
| Shift + 오른쪽 클릭 | 들렀다 갈 곳 더하기 |
| `S` · `Esc` | 고른 로봇 정지 · RTS 목표와 미션 모두 정지 |
| Shift + 1–9 · 1–9 | 무리 저장 · 고르기. 무리 패널도 같은 일을 하고, 모든 화면이 같은 무리를 본다 (토픽 `group`) |

- 노드는 `viz/nodes/rts` (목표 · 모일 자리) 와 `viz/nodes/group` 이다. 로봇마다 `navigate_to_pose` 로 스스로 간다: 미션의 정점 · 공용 구간은 보지 않는다.
- 미션이 모는 로봇은 거절한다. 그래프 밖으로 보낸 로봇은 정점을 내놓고, 빈 정점 0.25 m 안에 서면 다시 그 정점에 선다.

## 미션: 배차와 교통

중앙 서버 (viz-web) 안의 두 노드가 `artifacts/viz/fleet/` 의 그래프와 미션으로 로봇 네 대를 몬다. 이 폴더가 없으면 관제 없이 뜬다.

```mermaid
sequenceDiagram
    participant U as 관제 패널
    participant D as 배차
    participant T as 교통
    participant R as 로봇
    R->>D: 붙음
    D->>R: 공유 지도 · 출발점, load_map
    alt 지도를 못 넣음
        D-->>U: 오류, 조금 뒤 다시
    else
        D-->>U: 준비
    end
    U->>D: 시작 (keep / reassign, 인계 초)
    D->>T: 주문: 로봇을 목적지로
    loop 정점마다
        T->>T: 다음 정점 · 공용 구간이<br/>비기를 기다린다
        T->>R: navigate_to_pose
        R-->>T: 도착, 실패면 1 초 뒤 다시
    end
    T-->>D: 도착
    D->>D: runs/시각/result.json
```

- 미션의 로봇 하나에 E-STOP 이 걸리면 미션 전체가 끝난다. "출발점으로" 가던 길도 마찬가지다. 다른 로봇도 주행을 멈추고 (잠기지는 않는다), 풀어도 저절로 다시 가지 않는다. 다시 시작하는 것은 사람이 한다.
- 관제는 viz-web 안에 하나뿐이다. Qt 의 패널은 그 관제의 서비스 (`dispatcher/status` · `plan` · `run` · `go_home` · `stop`) 를 부르므로 viz-web 에도 붙인다: `SERVERS="127.0.0.1:9000 127.0.0.1:9001 127.0.0.1:9002 127.0.0.1:9003 127.0.0.1:9100" ./run-viz-qt.sh`. 한쪽에서 시작한 미션이 다른 쪽에도 그대로 보인다. viz-web 에 붙은 App 은 어느 것이나 이 서비스를 부를 수 있다: 막으려면 보안을 켠다.
- 배차 (`viz/nodes/dispatcher`): `keep` = 처음 담당 그대로, `reassign` = J17 을 가장 빨리 끝낼 로봇에게.
- 교통 (`viz/nodes/traffic_scheduler`): 정점과 공용 구간 (C · E · D · W) 은 한 대만 쓴다.
- 미션 중에 로봇이 끊기면 남은 주문은 보내지 않는다. 가던 로봇들은 제 길을 마저 간다. 끊긴 로봇의 마지막 정점, 가던 정점, 공용 구간은 막아 둔다: 아직 거기 서 있거나 받은 목표까지 마저 간다. 다른 로봇은 그 앞에서 기다리고, 돌아가는 길은 찾지 않는다.
  - 연결만 끊겼던 로봇은 다시 붙으면 있던 자리에서 준비된다. 지도를 다시 넣지 않고, 저절로 가지 않는다. `출발점으로` 를 누르면 거기서부터 간다.
  - 프로그램을 다시 켠 로봇은 지도를 받고 출발점에 있는 것으로 친다: 먼저 출발점에 갖다 둔다.
  - 치우고 다시 켜지 않을 로봇의 자리는 `./run-viz-web.sh` 를 다시 켜면 풀린다.
- 시뮬: `./run-viz-web.sh` 를 띄운 뒤 `./run-mission.sh` 가 `mission.json` 의 이름 그대로 (`pak` · `pa23` · `sikpi` · `turtle11`) 네 대를 출발점에 세운다. 이름이 다르면 배차가 그 로봇을 못 알아본다.

## 잰 값

노트북의 시뮬, 2026-12-24, 저마다 한 번. 다른 일이 함께 돌던 컴퓨터다. **진짜 로봇에서는 아직 안 쟀다.** 중앙 서버의 CPU 도 아직이다.

| | |
|---|---|
| 한 대가 붙어 와 0.8 m 앞 목표로 ([tests/smoke](../../tests/smoke)) | 0.61 m 주행, 목표와 0.20 m 에서 도착. 저장한 지도의 벽 838 칸 |
| 미션 (네 대, arena, `reassign`, 인계 3 초) | 넷 다 도착, 마지막이 35.7 초. **계획은 27.3 초**: 로봇마다 8–11 초씩 늦었다 |
| 로봇 한 대가 중앙 서버로 보내는 양 (Apps 탭에 보인 순간값, 깊이 카메라는 `pak` 만) | Apps 탭만 열면 0.25–0.32 MB/s, 네 대를 모두 그리는 2D · 3D 지도에서 0.53–0.75 MB/s |

## 알려진 한계

- 각 로봇의 SLAM `map` 원점은 시작 자리라, **SLAM 중인 로봇끼리**는 지도가 달라 겹쳐 보면 어긋난다. 같은 지도를 불러와 localization 한 로봇끼리만 위치가 맞는다 (마커도 같다).
- 받아 온 저장 지도는 2D 만 그린다 (3D 표면 없음). 복사 뒤 `slam_state.bin` 으로 localization 이 이어지는지는 시뮬레이터에서만 보았다.
- Qt · 터미널 viz 도 로봇 여러 대를 고르고 Qt 는 지도 복사도 된다. 관제 패널은 웹과 Qt 에 있고, 터미널 viz 에는 없다.

## 진행
- [x] ws 골격: 빌드 · 시뮬레이터 2대 · 앱 이름
- [x] `publish(to)` (srf-engine): 특정 앱에게만 명령
- [x] viz-web: 로봇 찾기 · 실행 중 연결 · 로봇별 상태 · 로봇 선택 (대상) · initialpose
- [x] 2D 지도 · 3D 지도: 로봇 표 (로봇별 오버레이) · 바닥 지도 · 공통 지도
- [x] 지도 복사 · 지도 origin / id · 로봇별 마커
- [x] Qt · 터미널 viz (관제 패널은 웹 · Qt)
- [x] 배차 · 교통 (시뮬레이터)
- [ ] 실기 (pak · pa23) 에서 새 엔진 (마커 노드) 확인
