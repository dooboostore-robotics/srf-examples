[English](README.md) · 한국어

# rl_pick — 집기 (내려가기) 정책 배우기

손이 물건 위 8 cm 에 온 때부터 닫을 자리에 설 때까지. 닫기 · 들기 · 접기는 미션이 하는 대로 정해진 동작이 하고, 다 접었을 때 물건이 손에 있는지로 채점한다. 관측 · 행동은 [env.py](env.py), 보상은 [reward.py](reward.py), 물건을 고르는 몫은 [command.py](command.py), 숫자는 모두 [env_cfg.py](env_cfg.py) · [agent.py](agent.py). 짜임과 실행 스크립트는 [../README_KO.md](../README_KO.md).

아직 배우지 않았다. 자리 오차가 작으면 곧게 내려가기가 이미 거의 다 집는다. 무엇을 보고 배울지 정한 뒤에 시작한다.

```bash
# 1. 배울 세상을 지금 시뮬레이터에서 꺼낸다 (여기서. world/out 은 git 에 안 넣음). 물건은 단단하다
cmake -S world -B world/build -DCMAKE_BUILD_TYPE=Release && cmake --build world/build --target export_world -j
mkdir -p world/out && world/build/export_world world/out
```

```bash
# 2. 견줄 상대 (ml/ 에서): 곧게 내려가기, 쥘 자리를 상수만큼 멀리 잡고 곧게 (sweep 은 그 상수를 훑는다)
./run-evaluate.sh rl_pick straight            # straight | best | sweep. 본 자리를 틀리게: env.error.standing.bias=[0.02,0]

# 3. 배운다 → rl_pick/runs/<시각>/
./run-training.sh rl_pick
```
