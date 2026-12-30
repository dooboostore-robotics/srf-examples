#!/bin/bash
# 체크포인트 → 정책 폴더 (policy.onnx · policy.yaml · samples.json). 과제는 경로에서 안다.
#
#   ./run-make-onnx.sh <과제>/runs/<시각>/checkpoints/model_N.pt [낼 폴더]     안 적으면 그 run 의 policy/
#
#   PYTHON=<파이썬>  다른 파이썬으로 (기본 libs/srf-gym/.venv)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 0
fi
python=${PYTHON:-$(git -C "$here" rev-parse --show-toplevel)/libs/srf-gym/.venv/bin/python}
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$python" -m srf_gym.export "$@"
