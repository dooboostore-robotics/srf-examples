#!/bin/bash
# 학습 run → report.html. 체크포인트마다 저절로 나오고, 이것은 지금까지의 기록으로 다시 만든다.
#
#   ./run-training-report.sh <과제>/runs/<시각>
#   ./run-training-report.sh <과제>              가장 최근 run
#
#   PYTHON=<파이썬>  다른 파이썬으로 (기본 libs/srf-gym/.venv)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 0
fi
python=${PYTHON:-$(git -C "$here" rev-parse --show-toplevel)/libs/srf-gym/.venv/bin/python}
if [[ -d "$here/$1/runs" ]]; then
  set -- "$(ls -d "$here/$1"/runs/*/ | tail -1)"
fi
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$python" -m srf_gym.report "$@"
