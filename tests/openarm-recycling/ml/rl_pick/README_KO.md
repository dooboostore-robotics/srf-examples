# rl_pick — 집으라는 것을 집는 정책 하나

벨트 옆의 팔이 물건의 자리를 받아, 다가가 쥐고 든다. 모든 팔에 같은 정책이 돈다: 왼팔로 배우고 오른팔은 거울로 본다. 무엇을 집을지와 통으로 가는 길은 그대로 `engine/picking` 의 규칙이 정한다.

이것은 **teacher** 다: 시뮬레이터의 정답 (물건의 자리 · 축 · 크기 · 빠르기) 을 본다. 로봇에 올리는 것이 아니다. 손목 카메라의 깊이를 보는 student 는 아직 없다.

## 배우기

세상은 벨트 시뮬레이터에서 꺼내고, 거기서 `srf_gym` 으로 배운다 (`mujoco-warp` · `rsl-rl-lib` · GPU 가 있어야 한다).

```bash
cd tests/openarm-recycling
build/export_pick_world --config artifacts/app.yaml --world configs/worlds/line.yaml --out ml/rl_pick/world/out
cd ml && export PYTHONPATH=$PWD:../../../libs/srf-gym
python -m rl_pick.test_env                  # 시험, GPU 없이
python -m srf_gym.train rl_pick --label first
python -m srf_gym.export rl_pick/runs/<run>/checkpoints/model_N.pt
```

- `world/new_items.py`: 배울 때 안 나온 크기의 표. 채점에만 쓴다 (`item.table=new_items.txt`).
- `item.scan_share`: 스캔한 진짜 물건 (`scan.py`) 의 몫. `world/out/scan` 에서 읽는다.

## 벨트 시뮬레이터에서 돌리기

```bash
build/simulator --config artifacts/app.yaml --world configs/worlds/line.yaml --pick --policy policy.onnx
```

정책은 관절 목표를 1 초에 50 번 옮긴다. 걸음마다 팔의 제어기를 지난다: 빠르기의 한계, 두 팔의 충돌 검사, 스스로 서기, E-STOP 이 규칙으로 집을 때와 똑같이 듣는다. 가속은 정책 쪽 (`PolicyReach`) 에서만 줄인다: 제어기는 가속을 안 본다. 정책은 한계 1.0 – 2.0 rad/s 에서 배웠고, `arms.yaml` 의 것을 읽는다.

## 알려진 한계

- 정책의 걸음이 벨트 · 난간 · 통에 닿는지는 아무도 안 본다. 규칙은 비켜서 계획하지만, 정책은 피하는 것을 배웠을 뿐이다.
- 정책은 두 팔이 가운데를 나눠 쓰는 것을 모른다. 두 팔의 충돌 검사만이 떼어 놓는다.
- 정책이 보는 것이 얼마나 오래된 것인지 안 본다.
- 물건은 원기둥 · 상자로, 스캔한 것은 볼록한 조각으로 부딪친다. 휘거나 구겨지지 않는다.

앞의 둘은 정책을 기본으로 켜기 전에 풀어야 한다. `--policy` 가 없으면 규칙이 집는다. 그 둘레에서 이 일로 달라진 것은 셋이다: 거절된 길 뒤에 팔이 먼저 서고 나서 다시 계획한다, 끝난 팔은 밖에 선 뒤에 가운데를 돌려준다, 통 위의 손은 정한 시간이 아니라 손가락이 벌어질 때까지 기다린다.
