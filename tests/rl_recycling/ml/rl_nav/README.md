# rl_nav — 주행 정책 배우기

지금 계획기가 낸 길을 따라 목표까지 가고, 길을 막은 상자는 돌아간다. 관측 · 행동은 [env.py](env.py), 보상은 [reward.py](reward.py), 장면을 고르는 몫은 [command.py](command.py), 숫자는 모두 [env_cfg.py](env_cfg.py) · [agent.py](agent.py). 짜임과 실행 스크립트는 [../README.md](../README.md).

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
