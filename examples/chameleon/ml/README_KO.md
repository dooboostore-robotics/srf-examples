[English](README.md) · 한국어

# ml — 카멜레온이 배우는 곳

도구는 [libs/srf-gym](../../../libs/srf-gym/README_KO.md)에 있고, 여기에는 과제만 있다.

| 과제 | 무엇 |
|---|---|
| [rl_walk](rl_walk) | 곧장 걸어 계단을 내려가고 오르고 바닥에 놓인 것들을 넘는다. 관측 389개, 관절 목표 16개, 25 Hz |

```bash
cmake -S rl_walk/world -B rl_walk/world/build -DCMAKE_BUILD_TYPE=Release && cmake --build rl_walk/world/build   # 한 번: C++ 시뮬레이터의 카멜레온을 학습용으로 내보낸다
rl_walk/world/build/export_world ../configs/app.yaml rl_walk/world/ground.yaml rl_walk/world/out
./run-training.sh rl_walk --label full                               # → rl_walk/runs/<시각>_full/ (policy/ 포함)
./run-training.sh rl_walk --label full --picture_interval 60 --video_interval 100 --video_envs 4   # 1분마다 배우던 세상 넷의 그림, 100번마다 영상
./run-training-board.sh rl_walk                                      # 모든 run 을 한 화면에, 배우는 동안에도
./run-evaluate.sh rl_walk rl_walk/runs/<시각>_full/checkpoints/model_<N>.pt   # 견줄 상대: stand, random
./run-evaluate.sh rl_walk picture                                    # → rl_walk/runs/worlds.png, near.png
cp rl_walk/runs/<시각>_full/policy/* ../artifacts/ml/rl_walk/        # 앱에 넣는다
```

**세계.** 네모 구덩이이고 세계마다 다르다. 둘레에서 열 칸 내려가고, 중간 바닥, 다시 열 칸, 문턱이 놓인 맨 아래, 그리고 반대편으로 똑같이 올라온다. 칸마다 높이(단계 높이의 80~100 %, 최고 10 cm)와 깊이(20~45 cm)가 다르다. 중간 바닥, 맨 아래 넓이, 문턱, 다가가는 각도도 무작위다. 네 세계 가운데 하나는 구덩이 대신 평지이고, 높이 6 cm까지의 블록·퍽(납작한 원통)·둥근 혹이 가득 깔려 있다. 구덩이의 중간 바닥과 맨 아래에도 놓인다. 넘어가면 그 세계는 더 높아진다. 앱에서 몰아 볼 수 있는 것이 `configs/simulator/worlds/pit.yaml`이다.

**보는 것.** 가야 할 속도, 갈 방향에서 돌아간 각도, 기울기, 도는 속도, 모터 16개의 각도·속도·부하, 마지막에 시킨 값, 두 OpenCR의 암페어, 둘레 바닥 높이 21 x 15칸(5 cm). 모두 실기에도 있는 값이다. 뜻은 [rl_walk/env.py](rl_walk/env.py) 맨 위에 있고, C++가 같은 값을 만드는지는 `samples.json`으로 시험한다(`tests/test_learned_walk.cpp`).

**보상.** 앞으로 가기와 넘어가기가 좋고, 넘어지기와 전력이 나쁘다. 미끄러짐, 발끼리 밀기, 급한 움직임에 대한 작은 벌점은 [rl_walk/env_cfg.py](rl_walk/env_cfg.py)에 있다.

계단, 점점 높아지는 단계, 바닥 높이 칸은 [legged_gym](https://github.com/leggedrobotics/legged_gym)을 따랐다. 다른 점은 모터와 보드의 부하를 본다는 것, 그리고 관절 목표가 제 속도 프로필을 가진 위치 서보의 목표라는 것이다.

화면에서는 **다리 → 정책**이다. 이것으로는 앞으로만 걷고, 나머지는 평평한 곳에서 기본 알고리즘으로 돌아가서 한다.
