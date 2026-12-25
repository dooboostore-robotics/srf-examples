#!/usr/bin/env bash
# run.sh 로 켠 서버를 끈다.  ./stop.sh [포트, 기본 8768]
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
port=${1:-8768}
file=$here/run/$port.pid
[ -f "$file" ] || { echo "[object-detector-server] :$port 은 run.sh 로 켠 것이 아니다" >&2; exit 1; }
pid=$(cat "$file")
if ps -o args= -p "$pid" 2>/dev/null | grep -qF "$here/server.py"; then  # 번호가 다른 프로그램에 다시 쓰였을 수 있다
  kill "$pid"
  for _ in $(seq 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
  if kill -0 "$pid" 2>/dev/null; then kill -KILL "$pid"; fi
  echo "[object-detector-server] :$port 껐다"
else
  echo "[object-detector-server] :$port 은 이미 꺼져 있다"
fi
rm -f "$file"
