#!/bin/bash
# 학습. 첫 인자는 과제 폴더 이름, 나머지는 그대로 넘긴다.
#
#   ./run-training.sh <과제> [--num_envs N] [--max_iterations N] [--label 이름] [--checkpoint model_N.pt] [env.이름=값 … agent.이름=값 …]
#
#   결과: <과제>/runs/<시각>[_이름]/{checkpoints/model_N.pt, params/{env,agent}.yaml, log.jsonl, report.html, policy/}
#   --checkpoint  그 모델에서 이어 배운다 (새 run 폴더에서)
#   --picture_interval 60 --picture_envs 4    60 초마다 배우던 세상 4 개의 그림
#   --video_interval 100 --video_envs 4       iteration 100 번마다 아무 세상 4 개의 영상 (ffmpeg)
#   예: ./run-training.sh rl_nav --num_envs 16 --max_iterations 2 env.device=cpu env.eval_num_envs=16     # 짧게 확인
#
#   PYTHON=<파이썬>  다른 파이썬으로 (기본 libs/srf-gym/.venv)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 0
fi
python=${PYTHON:-$(git -C "$here" rev-parse --show-toplevel)/libs/srf-gym/.venv/bin/python}
if [[ -f "$here/$1/train.py" && ! -f "$here/$1/__init__.py" ]]; then  # 강화학습이 아닌 과제 (object-detect): 자기 것을 돌린다
  task=$1; shift
  exec "$python" "$here/$task/train.py" "$@"
fi
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$python" -m srf_gym.train "$@"
