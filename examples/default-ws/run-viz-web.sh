#!/usr/bin/env bash
# srf_default_ws 프로젝트 웹 Viz 게이트웨이를 PC에서 빌드/실행해 Pi(기본 pak.local:9000)에 붙인다.
#   ./run-viz-web.sh
#   SRF_DEFAULT_WS_VIZ_HOST=10.2.150.138 SRF_DEFAULT_WS_VIZ_WEB_PORT=8080 ./run-viz-web.sh
#   SRF_DEFAULT_WS_VIZ_WEB_BIND=0.0.0.0 ./run-viz-web.sh    휴대폰 등 다른 기기에서도 (터미널에 나온 주소와 PIN 6 자리)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
# shellcheck source=paths.sh
source "$here/paths.sh"
host="${SRF_DEFAULT_WS_VIZ_HOST:-pak.local}"
robot_port="${SRF_DEFAULT_WS_VIZ_PORT:-9000}"
port="${SRF_DEFAULT_WS_VIZ_WEB_PORT:-8080}"
bind="${SRF_DEFAULT_WS_VIZ_WEB_BIND:-127.0.0.1}"

"$here/build.sh" viz-web

echo "[run-viz-web] http://localhost:$port/  (robot $host:$robot_port)"
exec "$SRF_BUILD_DIR/viz/web/srf_default_ws_viz_web" --config "$here/configs/app.yaml" --robot "$host:$robot_port" \
     --port "$port" --bind "$bind" "$@"
