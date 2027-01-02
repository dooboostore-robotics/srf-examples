[English](README.md) · 한국어

# rl_recycling

**분리수거 로봇에 배운 주행을 꽂았다.** 배운 정책과 원래 제어기를 바꿔 가며 견준다. 시뮬레이터에서만 돈다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-examples).

![작은 방 열여섯에 로봇, 상자, 목표가 하나씩 있다. 도착한 로봇은 초록이 된다](docs/images/front/hero.gif)

*방 열여섯에서 한꺼번에 달리는 배운 주행. 초록은 도착, 빨강은 실패. 시뮬레이션이고 빠르게 틀었다.*

| 배운 주행 | 집기는 다음이다 | 여기서 시작한다 |
|---|---|---|
| 배운 정책을 직접 만들어 넣고 켜야 돈다. 센서가 조용해지면 원래 제어기가 몬다. | 배운 집기를 꽂을 자리는 있지만 정책은 아직 없다. 지금은 곧게 내려간다. | [켜기](#켜기)대로 앱을 빌드하고 웹 화면을 연다. 진짜 로봇에는 붙지 않는다. |

## 무엇이 들어 있나

분리수거 로봇 (터틀봇3 + 오픈매니퓰레이터-X) 의 시뮬레이터 앱. 배운 주행 · 집기 정책 (ONNX) 을 끼워 원래의 방식과 견준다. 진짜 로봇에는 붙지 않는다.

## 흐름

```mermaid
flowchart LR
    M["미션"] -- "내리기 goal" --> K["rl_pick"]
    K -- "꺼짐 · 다른 goal" --> G["move_group"]
    K -- "켬" --> A["팔"]
    G --> A
    M -- "길" --> N["RlNav<br/>Controller"]
    N -- "켬: 정책" --> W["바퀴"]
    N -- "꺼짐 · 센서<br/>낡음: RPP" --> W
```

- 주행: 정책이 꺼져 있거나 없거나, `scan` · `imu` · `joint_states` 가 `sensor_timeout` (0.35 s) 넘게 낡으면 원래의 컨트롤러 (RPP) 가 몬다.
- 집기: `rl_pick` 은 `move_action` 자리를 넘겨받고, 내리기 goal 하나만 스스로 한다. 정책은 아직 없어 켜도 곧은 내리기다. 나머지는 `move_action_base` (move_group) 로 넘긴다.
- 사람이 세우기: App 고르는 창의 **E-STOP** 은 로봇을 통째로 세우고, 토크를 모두 풀고 (팔이 떨어진다), 모든 goal 을 끝내고, 풀 때까지 명령을 받지 않는다. **E-PAUSE** 는 토크를 쥔 채 똑같이 한다 ([opencr-srf](../../libs/opencr-srf/README_KO.md#e-stop)). Manipulator 패널의 "팔 멈추기" 는 MoveIt 궤적을 취소하고 미션을 끝내고 미션이 몰던 바퀴를 세우지만 잠그지는 않는다. 답이 없으면 빨간 글로 "멈췄는지 확인 못 했다" 라고 한다. 어느 쪽이든 이어서 하려면 사람이 미션을 다시 시작해야 한다.

| 파라미터 ([configs/rl_recycling.yaml](configs/rl_recycling.yaml)) | 기본 |
|---|---|
| `rl_controller_server` `FollowPath.enable` · `policy_folder` | false · 없음 |
| `rl_controller_server` `sensor_timeout` · `hold_current` | 0.35 s · 0.30 A |
| `rl_pick` `enable` · `rate` | false · 20 Hz |
| `rl_pick` `descend_speed` · `max_time` · `release_time` | 0.08 m/s · 6 s · 1.1 s |
| `moveit_planner` `read_esdf_world` | false |

**팔 둘레의 3D 지도** (`moveit_planner` 의 `read_esdf_world`, 실행 중에 켜고 끈다): 팔의 모든 길을 손목 카메라가 본 것에 대 보고, 무엇에 닿거나 지도가 없거나 2 초 넘게 오래됐으면 거절한다. 아무도 못 본 곳은 지나간다 (`unseen_space: free`). 이 스위치 하나가 `esdf` 노드도 켜고 끈다. 설정은 같은 파일에 있다. 알아 둘 것 둘:
- 미션은 무엇을 쥘지 말하지 않는다. 그래서 집을 물건도 손을 막는다.
- `rl_pick` 의 내리기는 planner 를 거치지 않아 검사하지 않는다.

## 켜기

```bash
examples/rl_recycling/build.sh
examples/rl_recycling/build/rl_recycling --port 9700 --relay          # 앱 (창 없음). -h 로 쓰는 법
examples/rl_recycling/run-viz-web.sh                                   # 웹 화면 http://localhost:8080/
```

월드 파일: 시설 · 수거함 · 로봇과 출발 자리는 `configs/simulator/worlds/recycling-facility.yaml` 에 있다 (다른 파일은 `--world 파일.yaml`). 물품과 상자는 `--seed` 로 흩뿌린다. 손으로 고치거나 `srf_simulator_editor 파일.yaml --package rl_recycling_description=configs/robots/rl_recycling_description` 로 고친다.

![웹 화면: 저장된 지도 위의 로봇, 찾는 자리와 통](docs/images/viz-2d.png)

정책은 기본으로 꺼져 있다. 주행 정책은 라이다가 있을 때만 켤 수 있다 (없으면 앱이 까닭을 말하고 뜨지 않는다).
센서는 `RL_RECYCLING_SLAM_SENSORS=lidar|camera|lidar+camera` 로 고른다.

## 재기

```bash
# 미션 8 판 (씨 3000~3007): 검출 서버 · 앱 · 검출기를 띄우고 끝나면 내린다. 결과는 <폴더>/result.csv
examples/rl_recycling/tools/trial.sh rl 9700 <폴더> --mission --from 3000 --count 8 --pick off --nav off --watch <폴더>/watch.jsonl
# 집기 30 판
examples/rl_recycling/tools/trial.sh rl 9700 <폴더> --from 2000 --count 30 --pick on
# 길을 막는 상자: 시작 2.5 초 뒤 (x, y, 방향) 에 놓고 14 초에 치운다
examples/rl_recycling/tools/trial.sh rl 9700 <폴더> --mission --items 0 --obstacles 0 --count 1 --skill '[{"skill":"goto","marker":"search_12"}]' --boxes "2.5,1.2,0.9,1.0,14"
```

`settled` 나 `reset` 이 0 인 판 (장면이 안 비워졌거나 안 되돌려졌다) 은 합에서 빠지고 몇 판이 빠졌는지 끝에 나온다.
집기는 "첫 시도에 쥔 것" 과 "다시 시도까지 쥔 것" 을 따로 센다. 같은 씨도 판마다 흔들린다: 두 번 돌린 차이보다 작은 차이는 말하지 않는다.

## 폴더

| 폴더 | 무엇 |
|---|---|
| `engine` | 노드 짜임 (SLAM · 주행 · 팔 · 미션), 로봇 모델 (`description`), 몸의 모양 (`robot_body`: 모델에서 셈한다. 숫자를 따로 적지 않는다) |
| `controllers` · `nodes` · `policy` | 정책을 끼우는 자리: 주행 (controller 플러그인), 집기 (노드), ONNX 실행 |
| `simulator` | 세상 · 로봇 |
| `object-detector` · `object-detector-server` | 물건 찾기 앱 · 모델 서버 |
| `ml` · `data-make` | 학습 · 학습 그림 만들기 ([ml/README.md](ml/README_KO.md)) |
| `artifacts` · `configs` | 미션 정책 · 팔 자세 · 보정 · 지도 · 앱 설정 |
| `viz/web` | 화면 |

## 상자

상자는 움직일 수 있는 장애물이다. 밀거나 치우지 않는다: 보이면 돌아가고, 돌아갈 길이 없으면 서서 기다리고 (`drive.blocked_wait_s`, 20 초), 그래도 막혀 있으면 그 목표를 뒤로 미룬다.
물건을 쥔 동안은 몸이 앞으로 길어진 것으로 본다 (0.167 m).

## 아직 꺼 둔 것

`artifacts/rl_recycling/configs/policy/mission/default.yaml` 의 두 줄. 재고 있는 중이라 기본은 끔이다.

- `drive.check_body`: 물러나기 · 제자리 돌기 앞에 몸이 벽 · 상자에 새로 닿는지 보고, 돌 자리가 없으면 곧게 앞뒤로 옮겨 낸다.
- `drive.avoid_items`: 지도에 오른 물건을 (지금 집을 것은 빼고) 주행의 장애물로 본다. 피할 길이 없으면 전처럼 지나간다.

앱의 `--rolling-resistance 0.018` 은 누운 물건이 카펫을 구를 때의 저항이다 (기본 0).

## 어디서 왔나

혼자 서는 폴더다. 처음에 아래에서 복사해 왔고, 그 뒤로는 따로 고친다 (원본을 고쳐도 여기는 안 바뀐다).

- `examples/recycling-ws` (커밋 `e8c642b`): `engine` · `simulator` · `object-detector` · `artifacts` · `configs` · `viz/web`. 상자 치우기 · 일정 · 웹의 VLA 화면은 뺐다.
- `examples/default-ws` (커밋 `72699f9`): `engine/ml/onnx_policy`.

원본을 읽는 곳은 하나 남았다: `tools/trial.sh` 가 견줄 때 (`base`), 그리고 `DETECT_SERVER` 를 안 주면 원본의 검출 서버를 쓴다.
