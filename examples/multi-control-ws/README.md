# multi-control-ws

로봇 여러 대 (지금은 2대) 를 노트북의 viz-web (서버) 하나로 조종하는 ws. 짜임은 recycling-ws · points-map-surface 와 같다 (`engine/` · `simulator/` · `viz/web` · 실행 스크립트).

- **로봇 이름 = 앱 이름 = 호스트명** (`$HOSTNAME`, 겹치면 `SRF_ROBOT_NAME` / `--name`). 토픽 이름은 그대로고, viz 가 앱 이름으로 구독 · 명령을 가린다 (`net::app_named`).
- 로봇이 viz 서버로 붙어 간다 (`SRF_VIZ_SERVER=<PC>:9100`, 로봇의 `run.sh`). 로봇 쪽은 9000 으로도 기다린다.

```
./run-simulators.sh        # 시뮬레이터 하나에 robot1 :9000 · robot2 :9001 (월드 하나, 창) — ROBOTS="t1:turtlebot,d1:drone@0;1.5" PORT0=9200 로 바꾼다, --headless 면 창 없이
./run-viz-web.sh           # http://localhost:8080/  (로봇 접속 :9100)
./stop-simulator.sh
```

시뮬레이터를 직접 띄울 때: 로봇 목록 (`이름:종류[@x;y;yaw]`, 쉼표로) 을 주면 **월드 하나에 여러 대**가 들어간다. 로봇마다 App 이 하나씩 (앱 이름 = 로봇 이름, 포트는 `--port` 부터 하나씩) — viz 에는 실기 여러 대처럼 보이고, 로봇끼리 부딪히고 서로의 라이다 · 카메라에 보인다.

```
SRF_VIZ_SERVER=127.0.0.1:9100 ./build/multi_control_simulator --robots "t1:turtlebot,t2:turtlebot-manipulator@1.5;0;3.14,d1:drone@0;1.5" --port 9000
```

진실 화면 위쪽 메뉴에서 로봇을 고르면 따라가기 (F) · 라이다 점 (L) · 키보드 조종 (WASD, 드론은 U/O · I/K) 이 그 로봇으로 간다. 오른쪽 탭 = 로봇마다 카메라 (`D435 <이름>`) · 팔.
종류: `turtlebot` · `turtlebot-camera` · `turtlebot-manipulator` · `drone` · `drone-lidar`. 로봇 하나는 예전처럼 `--robot 종류 --name 이름` 도 된다.

`--world room|town|arena` (드론만이면 town, arena = 레슨 20 · 21 경기장) · `--port` · `--artifacts` (기본 `artifacts` — 로봇마다 그 아래 `<이름>/`, 지도는 `<이름>/maps`. viz 중앙 서버 (App 이름 `viz`) 는 `artifacts/viz`).

## viz 에서 보이는 것

![2D 맵: 두 로봇이 한 지도 위에 — 로봇 표 · 바닥 지도 · 마커](docs/images/multi-2d.png)

| 어디 | 무엇 |
|---|---|
| **Apps** 탭 (srf-viz) | 모든 App "이름(id)" · 연결 · rtt · `로봇 찾기`. 로봇 App 은 `로봇` 꼬리표 + `대상으로` · `2D` / `3D` · `그리기`. `2D 맵 열기` / `3D 맵 열기` 버튼 |
| **2D 맵** · **3D 맵** 탭 (왼쪽 아래) | **로봇 표**: 행 = 로봇, 맨 앞 "전체" = 그 로봇 전체 켜기 · 끄기, 열 = TF · Scan · Points · 모델 · Plan · Local · Trail · 마커 (로봇마다 따로). 이름 = 명령 대상, 이름 밑 = 그 로봇이 지금 보는 지도, `기준` = 그 지도를 바닥 지도로 |
| 2D 맵 · 3D 맵 (오른쪽 아래) | **바닥 지도**: 지도 하나만 골라 그 위에 체크한 로봇들을 겹쳐 본다. 맨 위 "공통" = 같은 지도 (origin · id 같음) 를 가진 로봇들을 한 줄로 묶음 |
| **SLAM / Map** 패널 | 고른 로봇의 지도 목록만 (`이름 · origin/id`). `다른 로봇에서 지도 복사해 오기` → 팝업 |
| **지도 마커 · 구역** 패널 | 고른 로봇의 마커 · 구역 (찍기 · 편집 · 저장). 2D · 3D 에는 로봇마다 자기 것이 그려진다 |
| **Teleop** 패널 | 로봇 체크박스로 여러 대에 동시에 명령 |
| **RTS** (2D 맵 위쪽 `RTS` 버튼 · RTS 패널) | 게임처럼 여러 대 몰기: 왼쪽 클릭 · 끌기 = 고르기 (Shift 더하기 · 빼기), 오른쪽 클릭 = 이동 (끌기 = 도착 방향, Shift = 경유지 이어 붙이기), `S` = 고른 로봇 정지, `Esc` = 전체 정지 (RTS 목표 + Fleet 미션), `Shift+숫자` = 무리 저장 · `숫자` = 무리 고르기. 켜져 있으면 지도 옮기기는 가운데 버튼 끌기. 목표는 viz 의 `RtsNode` 가 로봇마다 보낸다 (Fleet 미션이 모는 로봇에는 안 보낸다). 고르면 기준 ★ (맨 위 대상 고르기) 이 마지막에 누른 로봇으로 바뀌고 Navigation `단일 목표` 의 `이동` 에 불이 들어온다 (★ 을 바꾸면 RTS 도 그 로봇을 고른다 · `취소 / 정지` 는 고른 로봇의 RTS 목표도 거둔다 · `이동` 을 누르면 Navigation 방식 = ★ 로봇 하나 · 왼쪽 클릭) |
| **Group** 패널 | 무리 (부대) 1 ~ 9: RTS 에서 고른 로봇을 번호에 넣기 · `고르기` · `정지` · `비우기`. 끊긴 로봇은 붉게 `(끊김)`. 무리는 viz 의 `GroupNode` 가 갖고 토픽 `group` (latched `std_msgs/String`, JSON `{"1":["waffle1","waffle2"]}`) 으로 낸다. 로봇 이름으로 적어 로봇이 다시 켜져도 이어진다 (viz 를 다시 켜면 비어 있다) |

![3D 맵: 같은 바닥 지도 위에 로봇과 점](docs/images/multi-3d.png)

- **바닥 지도 고르기**: 그 지도를 불러와 쓰는 로봇이 있으면 그 로봇의 지도 (live) 를, 아무도 안 쓰면 저장된 지도 (`map.pgm`) 를 받아 와 그린다 (2D 칸만). 고른 것은 브라우저 localStorage 에 저장돼 새로고침해도 유지된다.
- **표의 체크** (로봇별 켜기 · 끄기) 도 새로고침 뒤 유지된다. 새로 붙은 로봇은 켜진 채 나온다.

### 지도 복사와 지도 id

![다른 로봇의 지도를 복사해 오기](docs/images/map-copy.png)

- 지도마다 **origin** 과 **id** 가 있다 (`map.id`). 처음 만들 때 `origin = id`; 복사본은 origin 을 이어 받고, 지도를 고치거나 다시 저장하면 id 만 새로 바뀐다. origin · id 가 모두 같은 지도는 "같은 지도"로 묶인다.
- 로봇끼리는 서로 연결되지 않는다. PC 의 viz 가 한 로봇에서 파일을 읽어 (`get_map_file`) 다른 로봇에 쓴다 (`put_map_file`, 256 KiB 조각).
- 복사본을 쓰려면 `복사하고 사용` (복사 후 load → localization) 또는 `복사만` 후 목록에서 load.

## 알려진 한계

- 각 로봇의 SLAM `map` 원점은 시작 자리라, **SLAM 중인 로봇끼리**는 지도가 달라 겹쳐 보면 어긋난다. 같은 지도를 불러와 localization 한 로봇끼리만 위치가 맞는다 (마커도 같다).
- 받아 온 저장 지도는 2D 만 그린다 (3D 표면 없음). 복사 뒤 `slam_state.bin` 으로 localization 이 이어지는지는 시뮬레이터에서만 보았다.
- Qt viz 에는 아직 없다 (웹만).
- RTS: 여러 대를 보내면 지금 상대 배치를 지키고 (1 m 넘게 흩어져 있으면 0.5 m 격자로 모은다) 벽은 보지 않는다 — 대형 자리가 벽 위면 그 로봇은 실패로 남는다. 로봇들이 같은 지도 위에 있어야 같은 점이 같은 곳이다.

## 진행
- [x] ws 골격: 빌드 · 시뮬레이터 2대 · 앱 이름
- [x] `publish(to)` (srf-engine): 특정 앱에게만 명령
- [x] viz-web: 로봇 찾기 · 실행 중 연결 · 로봇별 상태 · 로봇 선택 (대상) · initialpose
- [x] 2D 맵 · 3D 맵: 로봇 표 (로봇별 오버레이) · 바닥 지도 · 공통 지도
- [x] 지도 복사 · 지도 origin / id · 로봇별 마커
- [x] RTS 조작 (고르기 · 오른쪽 클릭 이동 · 경유지 · 정지 · 무리)
- [ ] Qt viz
- [ ] 실기 (pak · pa23) 에서 새 엔진 (마커 노드) 확인
