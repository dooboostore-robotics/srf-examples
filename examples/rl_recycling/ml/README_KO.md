[English](README.md) · 한국어

# ml — 분리수거 로봇이 배우는 곳

도구는 [libs/srf-gym](https://github.com/dooboostore-robotics/srf-gym/blob/main/README_KO.md), 여기는 과제만 있다. 짜임 · 이름 · 실행 방식은 우리 Isaac Lab 학습 폴더를 따른다.

## 흐름

```mermaid
flowchart LR
    S["미션 시뮬<br/>· 계획기"] -- "export_world" --> W["배울 세상<br/>MJCF · 장면"]
    W --> T["run-training"]
    T --> R["runs/시각<br/>체크포인트"]
    R --> E["run-evaluate<br/>report.html"]
    R --> O["run-make-onnx"]
    O --> A["앱에 끼운다<br/>(기본 꺼짐)"]
```

| 폴더 | 무엇 |
|---|---|
| [rl_nav](rl_nav) | 주행 정책 (강화학습) |
| [rl_pick](rl_pick) | 집기 정책 (강화학습). 아직 안 배움 |
| object-detect | 물건 찾기 (이미지 학습). 배우기는 `srf_gym.supervised` 가 하고, 망 · 데이터 · 채점이 자기 것이다 |
| [robot_cfg.py](robot_cfg.py) | 두 강화학습 과제가 같이 쓰는 로봇의 숫자 (몸 · 바퀴 · 팔 모터). 관절 한계는 모델에서 읽는다 |

```bash
./run-training.sh rl_nav --num_envs 1024 --label v2 env.rewards.near=-2.0    # → rl_nav/runs/<시각>_v2/
./run-evaluate.sh rl_nav rl_nav/runs/<시각>/checkpoints/model_610.pt         # 또는 견줄 상대: pursuit
./run-make-onnx.sh rl_nav/runs/<시각>/checkpoints/model_610.pt <낼 폴더>
./run-training-report.sh rl_nav                                              # 가장 최근 run 의 report.html
```

`-h` 로 쓰는 법. 파이썬은 `libs/srf-gym/.venv` (`libs/srf-gym/setup.sh` 로 만든다), 다른 것은 `PYTHON=<파이썬>`.
진짜 로봇에서 잰 값 (srf-twin 의 fit.json) 은 [robot_cfg.py](robot_cfg.py) 의 `NAME` · `CALIBRATION` 에 적는다. 비우면 (기본) 손으로 적은 범위로 흔든다. 지금 읽는 것은 rl_nav 의 바퀴 비 · 바닥 마찰 · 몸무게뿐이고, 지연은 읽지 않는다. 무엇으로 흔들었는지는 run 의 `params/env.yaml` 의 `randomize.source` 에 남는다.
설정은 과제의 `env_cfg.py` · `agent.py` 에 있고 명령줄에서 `env.<이름>=값` · `agent.<이름>=값` 으로 바꾼다. 물려받은 값까지 합친 전체가 run 마다 `params/{env,agent}.yaml` 에 남고, 채점 · 내보내기는 그것을 읽는다.

## 과제 폴더

```text
__init__.py   등록 (register)          env.py       관측 · 행동 · 종료 · 흔들기
env_cfg.py    환경의 숫자 전부          command.py   판마다 줄 일 (장면 · 길 · 물건)
agent.py      학습자 (PPO) 값           reward.py    보상 항 (항마다 기록된다)
evaluate.py   재는 것 · 견줄 상대       test_env.py  시험: ml/ 에서 python -m unittest rl_nav.test_env
world/        배울 세상을 시뮬레이터에서 꺼내는 도구
```

## Isaac 과 다르게 한 것

| 무엇 | Isaac | 여기 | 까닭 |
|---|---|---|---|
| 시뮬레이터 | Isaac Sim (USD) | mujoco-warp (MJCF) | 미션 시뮬이 MuJoCo 다. 같은 세상에서 배워야 견줄 수 있다 |
| 학습 스크립트 | Isaac Lab 의 train.py · play.py | `srf_gym.train` · `evaluate` · `export` | 그 스크립트는 Isaac Sim 을 켠다. 학습기는 같은 RSL-RL 이다 |
| 재생 (`--play`) | run-training.sh 안 | `run-evaluate.sh` | 창으로 보는 것이 아니라 정한 장면을 한 판씩 채점한다 |
| 덮어쓰기 | Hydra | 같은 꼴 (`env.x.y=값`), Hydra 없이 | 의존을 늘리지 않는다. 없는 이름 · 틀린 형은 멈춘다 |
| 로봇 파일 | 과제 폴더마다 | `robot_cfg.py` 하나 | 같은 로봇이다. 둘이면 어긋난다 |
| 보고서 코드 | 과제마다 report.py | `srf_gym.report` 하나, 그림만 과제의 evaluate.py | 같은 까닭 |
| 결과 자리 | `artifacts/<과제>/training/` | `<과제>/runs/` | 이미 있는 run 을 옮기지 않는다 |
| 기록 | TensorBoard event | `log.jsonl` + `report.html` | 파일 하나로 끝난다 |
| 관측 · 보상 | DirectRLEnv 안에서 계산 | 이름 붙은 항목 (Isaac Lab 의 manager 방식) | 정책 폴더의 이름 · 차례가 여기서 나오고 보상이 항마다 기록된다 |

| 실행 스크립트 | 여기 | 까닭 |
|---|---|---|
| run-training.sh | 있음 | |
| run-make-onnx.sh | 있음 (`--quantize` 없음) | 정책이 작아 이득이 없다 |
| run-training-report.sh | 있음 | |
| run-evaluate.sh | 더 있음 | `--play` 자리 |
| run-calibration.sh | 없음 | 진짜와 시뮬을 맞추는 것은 srf-twin 이 한다 |
| run-usd.sh | 없음 | USD 를 안 쓴다. 세상은 과제의 `world/` 가 꺼낸다 |
| run-world.sh | 없음 | 창으로 보는 것은 미션 시뮬이 한다 |
| run-tensorboard.sh · run-tb-summary.sh | 없음 | TensorBoard 기록이 없다. 곡선은 report.html, 숫자는 학습 중 터미널에 |

## 옛 run

`params/` 가 없는 run 은 채점 · 내보내기 · 이어 배우기를 하지 않고 멈춘다: 무엇으로 배웠는지 모른다. 2026-12-24 08 시 앞의 run 가운데 `20261223-235651` 과 `20261224-055335` 에는 그 run 의 `train.yaml` 값을 옮겨 적어 두었다. 그때의 보고서는 다시 만들지 못한다 (`report.json` 이 없다).
