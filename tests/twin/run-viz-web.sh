#!/usr/bin/env bash
# 웹 Viz (일반 뷰어) → http://localhost:8080/
#   ./run-viz-web.sh                          로봇 (./run-simulator.sh · ./run-real.sh, 기본 127.0.0.1:9000)
#   SERVER=127.0.0.1:9300 ./run-viz-web.sh    twin-meter 가 다시 만드는 세상 (PORT=9300 ./run-twin-meter.sh 로 켰을 때)
#   ./run-viz-web.sh --config configs/web-both.yaml   로봇과 twin-meter 둘 다: 지도 패널의 "다른 로봇에서 지도 복사" 로 잰 지도를 로봇에 옮긴다
#   WEB_PORT=8080
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
echo "[run-viz-web] http://localhost:${WEB_PORT:-8080}/  (server ${SERVER:-127.0.0.1:9000})"
exec "$here/build/viz_web" --config "$here/configs/app.yaml" --server "${SERVER:-127.0.0.1:9000}" --port "${WEB_PORT:-8080}" "$@"
