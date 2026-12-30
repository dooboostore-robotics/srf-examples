#!/usr/bin/env bash
# 조종 화면: http://localhost:8080/     WEB_PORT=8080     --bind 0.0.0.0: 다른 기기에서도
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
exec "$here/build/swarm_viz_web" --config "$here/secrets/viz.yaml" --port "${WEB_PORT:-8080}" "$@"
