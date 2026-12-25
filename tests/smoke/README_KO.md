[English](README.md) · 한국어

# smoke

라이브러리를 고친 뒤, 앱마다 시뮬을 창 없이 띄워 가장 작은 진짜 일을 하나 시킨다. 한 앱에 한 줄 (통과 · 실패 · 초 · 까닭) 이 나오고, 하나라도 실패면 1 로 끝난다.

## 흐름

```mermaid
flowchart LR
    R["run-smoke.sh"] --> B["앱을 짓는다"]
    B --> A["앱을 띄운다<br/>창 없이"]
    A --> C["smoke_client<br/>일 하나"]
    C --> K["끄고<br/>끝값을 본다"]
    K --> O["한 줄<br/>통과 · 실패"]
```

## 돌리기

```bash
tests/smoke/run-smoke.sh                             # 전부
tests/smoke/run-smoke.sh recycling-ws rgbd-slam      # 고른 것만
```

| 이름 | 시키는 일 |
|---|---|
| `recycling-ws` | 저장된 지도에서 0.7 m 앞으로 주행. 원본 폴더에는 쓰지 않는다 (복사본) |
| `multi-control-ws` | 로봇이 viz 서버 자리로 붙어 오고, 주행 · 지도 저장 |
| `physical-ai-ws` | 진짜 역할과 복제를 띄워, 맞춘 복제가 더 붙어 있나 |
| `rl_recycling-lidar` · `rl_recycling-lidar+camera` | 미션을 시작해 0.5 m 떠나나. GPU 와 원본의 YOLO 를 쓴다 |
| `rgbd-slam` | 녹화를 되돌려 지도를 저장 |
| `default-ws` | 지금 안 쓰는 앱이라 이름을 적을 때만 돈다 |

| 환경 변수 | 기본 | |
|---|---|---|
| `BUILD` | `tests/build/smoke` | 빌드 폴더 |
| `JOBS` | `nproc` | |
| `NO_BUILD=1` | | 지어 둔 것으로 |
| `CMAKE_ARGS` · `LIBREALSENSE_ROOT` | | cmake 에 넘길 것 · `rgbd_slam_real` 을 지을 때 |
| `PORT` | 9500 | 여기부터 셋을 쓴다. 남이 쓰고 있으면 실패다 |
| `OUT` | 임시 폴더 | 로그 · 지도. 임시 폴더는 다 통과하면 지운다 |
| `BAG` | | `rgbd-slam` 이 되돌릴 녹화. 녹화는 git 에 없다 |

## 잰 값

노트북의 시뮬, 2026-12-24, 한 번. 이 시험은 **앱이 도는지**만 본다: 정확도를 재는 것이 아니다.

| 이름 | 나온 것 |
|---|---|
| `recycling-ws` | 0.72 m 주행, 목표와 0.15 m |
| `multi-control-ws` | 0.61 m 주행, 목표와 0.20 m, 지도의 벽 838 칸 |
| `physical-ai-ws` | 바퀴 차이 47.10° → 0.10° (진짜의 값을 그대로 줬을 때) |
| `rl_recycling-lidar` · `+camera` | 0.51 · 0.50 m 떠났다 |
| `rgbd-slam` | 넣은 장 674, 지도의 벽 323 칸 |

같은 날 앞서 돌린 것에서는 실패도 나왔다: `rl_recycling` 둘은 진실값이 안 와서, `recycling-ws` 는 길이 없다고 해서.

## smoke_client

떠 있는 앱에 붙어 일 하나를 시키는 프로그램. 0 이면 됐다.

```bash
smoke_client drive --x X --y Y                 # navigate_to_pose 로 그 자리까지 (0.3 m 넘게 떨어진 곳)
smoke_client plan                              # 팔 계획만: 지금 손끝에서 2 cm 위
smoke_client save --name N                     # 지도에 벽이 있나 보고 저장
smoke_client moved --topic T --distance M      # 그 토픽의 로봇이 M 만큼 떠났나
```

`--server HOST:PORT` 로 붙거나 `--listen PORT` 로 로봇이 붙어 오기를 기다린다. `--seconds N` 은 기다리는 끝.
