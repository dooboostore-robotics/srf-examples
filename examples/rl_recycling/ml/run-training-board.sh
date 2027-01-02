#!/bin/bash
# 배운 기록들을 한 화면에서 견준다 (TensorBoard 처럼). 배우는 동안에는 저절로 이어 그린다. 이 컴퓨터에서만 열린다.
#
#   ./run-training-board.sh <과제>                 그 과제의 run 모두
#   ./run-training-board.sh <폴더> [--port 6006]   runs 폴더나 run 하나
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
  set -- "$here/$1/runs" "${@:2}"
fi
exec "$python" -m srf_gym.board "$@"
