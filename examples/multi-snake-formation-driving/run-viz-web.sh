#!/usr/bin/env bash
# The control room: http://localhost:8080/   The robots connect to the peer port (9100)
#   WEB_PORT=8080 PEER_PORT=9100 BIND=127.0.0.1 ./run-viz-web.sh [--map lab]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
exec "${BUILD_DIR:-$here/build}/snake_formation_viz_web" --config "$here/configs/app.yaml" --port "${WEB_PORT:-8080}" --bind "${BIND:-127.0.0.1}" --peer-port "${PEER_PORT:-9100}" "$@"
