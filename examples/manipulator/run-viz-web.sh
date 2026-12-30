#!/usr/bin/env bash
# 웹 화면 → http://localhost:8080/   앱 (./run-simulator.sh · ./run-real.sh) 에 붙는다. SERVER=127.0.0.1:9000 WEB_PORT=8080
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
echo "[run-viz-web] http://localhost:${WEB_PORT:-8080}/  (server ${SERVER:-127.0.0.1:9000})"
exec "$here/build/viz_web" --config "$here/configs/app.yaml" --server "${SERVER:-127.0.0.1:9000}" --port "${WEB_PORT:-8080}" "$@"
