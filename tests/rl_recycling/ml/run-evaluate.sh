#!/bin/bash
# 채점. 첫 인자는 과제 폴더 이름.
#
#   ./run-evaluate.sh <과제> <model_N.pt | 견줄 상대> [env.이름=값 …]
#
#   견줄 상대: rl_nav 는 zero · random · pursuit, rl_pick 은 straight · best · sweep
#   배운 정책이면 설정은 그 run 의 params/ 에서 읽는다
#   예: ./run-evaluate.sh rl_nav rl_nav/runs/<시각>/checkpoints/model_610.pt env.command.scenes=scenes_final.txt
#
#   PYTHON=<파이썬>  다른 파이썬으로 (기본 libs/srf-gym/.venv)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 0
fi
python=${PYTHON:-$(git -C "$here" rev-parse --show-toplevel)/libs/srf-gym/.venv/bin/python}
if [[ -f "$here/$1/evaluate.py" && ! -f "$here/$1/__init__.py" ]]; then  # 강화학습이 아닌 과제 (object-detect): 자기 것을 돌린다
  task=$1; shift
  exec "$python" "$here/$task/evaluate.py" "$@"
fi
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$python" -m srf_gym.evaluate "$@"
