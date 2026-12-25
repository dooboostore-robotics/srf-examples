#!/usr/bin/env bash
# 물체 검출기 서버를 켠다. 옵션은 server.py 그대로 (기본: --models models, 127.0.0.1:8768). 끄기: ./stop.sh [포트]
#   PYTHON  onnxruntime · pillow · numpy · pupil_apriltags 가 있는 파이썬 (꼭 준다)
#   ./run.sh                                      models/ 아래의 모델
#   ./run.sh --models DIR --port 8770             다른 폴더 · 다른 포트
#   ./run.sh --host 0.0.0.0                       밖에서도 부르게 (암호가 없다: 믿는 망에서만)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
python=${PYTHON:?"PYTHON=<onnxruntime · pupil_apriltags 가 있는 파이썬> ./run.sh …"}
port=8768 models=(--models "$here/models")
args=("$@")
for ((i = 0; i < $#; i++)); do
  case "${args[i]}" in
    --port) port=${args[i + 1]} ;;
    --port=*) port=${args[i]#*=} ;;
    --models | --models=*) models=() ;;
  esac
done
mkdir -p "$here/run"
health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health"; }
if health >/dev/null 2>&1; then
  echo "[object-detector-server] :$port 에 이미 무엇이 돌고 있다: $(health)" >&2
  exit 1
fi
PYTHONDONTWRITEBYTECODE=1 nohup "$python" "$here/server.py" ${models[@]+"${models[@]}"} "$@" >"$here/run/$port.log" 2>&1 </dev/null &
echo $! >"$here/run/$port.pid"
for _ in $(seq 60); do
  health >/dev/null 2>&1 && { echo "[object-detector-server] :$port $(health)"; exit 0; }
  kill -0 "$(cat "$here/run/$port.pid")" 2>/dev/null || break
  sleep 0.5
done
echo "[object-detector-server] 못 켰다:" >&2
tail -5 "$here/run/$port.log" >&2
rm -f "$here/run/$port.pid"
exit 1
