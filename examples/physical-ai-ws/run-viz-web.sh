#!/usr/bin/env bash
# 웹 Viz 서버 → http://localhost:8080/. 로봇이 이 PC 의 피어 포트 (9100) 로 붙어 온다 (로봇의 app.yaml network.servers)
#   BIND=0.0.0.0 ./run-viz-web.sh   다른 기기에서도 (터미널에 나온 주소와 PIN).   WEB_PORT=8080 PEER_PORT=9100
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
exec "$here/build/physical_ai_viz_web" --config "$here/artifacts/viz/configs/app.yaml" --port "${WEB_PORT:-8080}" --bind "${BIND:-127.0.0.1}" --peer-port "${PEER_PORT:-9100}" "$@"
