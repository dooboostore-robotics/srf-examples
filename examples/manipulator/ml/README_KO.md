[English](README.md) · 한국어

# ml — 팔이 배우는 곳

도구는 [libs/srf-gym](../../../libs/srf-gym/README_KO.md), 여기는 과제만 있다.

| 과제 | 무엇 |
|---|---|
| [rl_reach](rl_reach) | 손끝을 목표 자리와 숙인 각으로 보낸다. 관측 12, 관절 속도 4, 25 Hz |

```bash
./run-training.sh rl_reach --label fast                              # → rl_reach/runs/<시각>_fast/ (policy/ 까지 나온다)
./run-training.sh rl_reach --label gentle env.action.speed=0.6 env.command.period=6.0 env.episode_length_s=12.0
./run-evaluate.sh rl_reach rl_reach/runs/<시각>_fast/checkpoints/model_<N>.pt     # 견줄 상대: inverse
cp rl_reach/runs/<시각>_fast/policy/* ../artifacts/ml/rl_reach/fast/     # 앱에 끼운다
```

느린 정책은 목표마다 시간을 더 줘야 배운다: 0.6 rad/s 에 3 초로는 못 배웠다.

채점 (학습 세상, 도착 = 5 mm · 3°):

| | 도착 | 손끝 오차 | 각 오차 | 걸린 시간 | 가장 빠른 관절 |
|---|---|---|---|---|---|
| `fast` (한계 1.2 rad/s) | 79 % | 4.6 mm | 1.2° | 1.8 s | 1.27 rad/s |
| `gentle` (한계 0.6 rad/s) | 95 % | 4.4 mm | 0.7° | 2.8 s | 0.67 rad/s |
| `inverse` (역기구학으로 바로) | 22 % | 7.7 mm | | | |

앱의 제어기에서 도는 결과는 [../README_KO.md](../README_KO.md). 정책 폴더는 `policy.yaml` (이름 · 크기 · 해시), `policy.onnx`, `samples.json` 이다. 관측의 정의는 [rl_reach/env.py](rl_reach/env.py) 맨 위에 있고, C++ 이 같은 것을 만드는지는 `samples.json` 으로 시험한다 (`tests/test_reach.cpp`).
