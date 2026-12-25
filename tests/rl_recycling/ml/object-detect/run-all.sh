#!/usr/bin/env bash
# 데이터 → 학습 → 채점 → 서버를 차례로. 멈췄다 같은 이름으로 다시 부르면 이어 한다. 드는 메모리 · 시간 · 디스크는 README.md.
#   PYTHON_SERVER=<서버의 파이썬> ./run-all.sh <실행 이름> [견줄 모델 폴더…]
#   예: PYTHON_SERVER=~/venv/bin/python ./run-all.sh v1 ~/models/obb_40k
# PORT 는 서버의 포트 (기본 8768). PYTHON_SERVER 는 onnxruntime · pupil_apriltags · opencv · yaml 이 있는 파이썬 (GPU 로 재려면 onnxruntime-gpu).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
name=${1:?"쓰는 법: PYTHON_SERVER=<파이썬> ./run-all.sh <실행 이름> [견줄 모델 폴더…]"}
server_python=${PYTHON_SERVER:?"PYTHON_SERVER 가 없다"}
shift
run=$here/runs/$name server=$here/../../object-detector-server data=$here/../../data-make
python=${PYTHON:-$here/../../../../libs/srf-gym/.venv/bin/python}
export PYTHONDONTWRITEBYTECODE=1

"$python" "$data/make.py" "$data/config/data.yaml"
"$here/../run-training.sh" object-detect --run "$run"
model=$(ls -d "$run"/models/*/)
PYTHON=$server_python "$here/../run-evaluate.sh" object-detect "$model" "$@" --speed --out "$run"
mkdir -p "$server/models"
cp -r "$model" "$server/models/"
PYTHON=$server_python "$server/run.sh" --port "${PORT:-8768}"
