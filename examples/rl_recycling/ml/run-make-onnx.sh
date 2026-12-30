#!/bin/bash
# 체크포인트 → 정책 폴더 (policy.onnx · policy.yaml · samples.json). 과제는 경로에서 안다.
#
#   ./run-make-onnx.sh <과제>/runs/<시각>/checkpoints/model_N.pt [낼 폴더]     안 적으면 그 run 의 policy/
#   ./run-make-onnx.sh object-detect …                                       자기 export.py 를 돌린다
#
#   PYTHON=<파이썬>  다른 파이썬으로 (기본 libs/srf-gym/.venv)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 0
fi
python=${PYTHON:-$(git -C "$here" rev-parse --show-toplevel)/libs/srf-gym/.venv/bin/python}
if [[ -f "$here/$1/export.py" && ! -f "$here/$1/__init__.py" ]]; then  # 강화학습이 아닌 과제 (object-detect): 자기 것을 돌린다
  task=$1; shift
  exec "$python" "$here/$task/export.py" "$@"
fi
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$python" -m srf_gym.export "$@"
