[English](README.md) · 한국어

# rl_nav — 주행 정책 배우기

지금 계획기가 낸 길을 따라 목표까지 가고, 길을 막은 상자는 돌아간다. 관측 · 행동은 [env.py](env.py), 보상은 [reward.py](reward.py), 장면을 고르는 몫은 [command.py](command.py), 숫자는 모두 [env_cfg.py](env_cfg.py) · [agent.py](agent.py). 짜임과 실행 스크립트는 [../README_KO.md](../README_KO.md).

```bash
# 1. 배울 세상을 지금 시뮬레이터 · 계획기에서 꺼낸다 (여기서. world/out 은 git 에 안 넣음)
#    MuJoCo 는 srf-simulator 가 찾는다: 깔린 것이 없으면 받아서 짓는다. 이미 지어 둔 것은 -Dmujoco_DIR=<mujocoConfig.cmake 폴더>
cmake -S world -B world/build -DCMAKE_BUILD_TYPE=Release && cmake --build world/build --target export_world -j
mkdir -p world/out && world/build/export_world world/out
```

```bash
# 2. 배운다 (ml/ 에서) → rl_nav/runs/<시각>/
./run-training.sh rl_nav                      # 이어서: --checkpoint rl_nav/runs/<시각>/checkpoints/model_99.pt
./run-evaluate.sh rl_nav rl_nav/runs/<시각>/checkpoints/model_99.pt      # 마지막 숫자: env.command.scenes=scenes_test.txt (고를 때는 안 쓴다)
./run-evaluate.sh rl_nav pursuit              # 견줄 상대: zero | random | pursuit
```

## 몸

닿음 · 틈 (clearance) · 계획기의 길이 모두 같은 몸을 쓴다: 모델의 충돌 모양 전부를 주행 자세에서 바닥에 비춘 다각형 (`../robot_cfg.py` 의 `footprint`, 앞 0.0855 · 뒤 0.197 · 폭 0.306 m). 물건을 든 판은 앞이 0.167 m 까지 나온다 (`held`), 정지 · 감속 다각형도 그만큼 앞으로 길어진다. 든 물건은 물리에 없고 (무게만) 몸이 겹치면 닿은 것으로 친다.
손으로 고치지 않는다: 로봇 모델이 바뀌면 시험이 모델의 값을 알려 주고, 그 값을 적은 뒤 1 번으로 장면을 다시 꺼낸다.

## 잰 값

노트북의 시뮬, 2026-12-24. 정책은 run `20261224-055335` 의 `model_610.pt` (1,500 만 걸음), 장면 500 개를 씨 3 개로 (1,500 판). **진짜 로봇에서는 아직 안 쟀다.** 앱의 컨트롤러 (RPP) 와는 견주지 않았다.

| | 도착 | 닿음 | 시간 초과 |
|---|---|---|---|
| 정책 | 96.8 % | 0.7 % | 2.5 % |
| pursuit (0.2 m/s 로 길만 따라간다) | 86.1 % | 0.7 % | 13.1 % |

지연을 정해 놓고 정책만 (상자를 놓는 규칙을 바꾸기 전에 잰 것이라 위 표와 바로 견줄 수 없다):

| 명령이 늦는 시간 | 0 | 50 | 100 | 150 | 200 ms |
|---|---|---|---|---|---|
| 도착 (%) | 96.7 | 96.7 | 96.5 | 96.5 | 96.7 |
| 닿음 (%) | 0.3 | 0.5 | 0.5 | 0.6 | 0.7 |
| 걸린 시간 (s) | 6.67 | 6.68 | 6.84 | 6.97 | 7.09 |

이 정책은 몸이 지금보다 작게 적혀 있던 때, 지연 0–100 ms 로 배웠다. 지금 몸과 지연 (0–200 ms) 으로는 아직 다시 안 배웠다.

## 다시 계획하기

`env.replan.enabled=true` 면 앱처럼 라이다가 본 상자를 지도에 쌓고, 1 s 마다 길이 막혔는지 보아 로봇 자리에서 길을 다시 낸다 (`planner.py` 가 srf-nav 의 비용 · 길 찾기와 같은 답을 낸다: 시험이 `world/out/plans.txt` 의 답안과 견준다). 길이 없으면 서서 다시 묻고, 그동안은 벌이 없다. 기본은 끔이고, 끄면 장면에 적힌 길 하나를 끝까지 쓴다.
막혔다는 판정도 앱의 것 그대로다: 상자가 길에서 0.0855 m (몸 앞 끝) 안이면 막힌 것, 0.0855–0.153 m 면 몸 옆이 걸리는데도 막히지 않은 것으로 친다. 단순 추종은 그런 자리에서 정지 다각형에 걸려 판이 끝날 때까지 선다. 채점표의 replans · waited 가 다시 낸 횟수와 서서 기다린 시간이다.
마지막 숫자는 `env.command.scenes=scenes_rules.txt` (고를 때는 안 쓴다).

채점의 상대 pursuit 는 0.2 m/s 로 길만 따라가고 상자를 모른다. 이것을 이긴다고 앱의 컨트롤러 (RPP) 를 이기는 것이 아니다: 그 말은 미션 비교에서만 한다.
