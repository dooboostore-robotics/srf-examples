#!/bin/bash
# 채점. 첫 인자는 과제 폴더 이름.
#
#   ./run-evaluate.sh <과제> <model_N.pt | 견줄 상대> [env.이름=값 …]
#
#   견줄 상대: rl_walk 는 stand · random. picture 는 환경의 그림 (rl_walk/runs/*.png)
#   배운 정책이면 설정은 그 run 의 params/ 에서 읽는다
#   예: ./run-evaluate.sh rl_walk rl_walk/runs/<시각>/checkpoints/model_610.pt
#
#   PYTHON=<파이썬>  다른 파이썬으로 (기본 libs/srf-gym/.venv)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 0
fi
python=${PYTHON:-$(git -C "$here" rev-parse --show-toplevel)/libs/srf-gym/.venv/bin/python}
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$python" -m srf_gym.evaluate "$@"
