#!/usr/bin/env bash
# The web viewer: http://localhost:8080/     SERVER=host:port (default 127.0.0.1:9000) WEB_PORT=8080     --bind 0.0.0.0: from other devices too
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
exec "$here/build/chameleon_viz_web" --config "$here/configs/app.yaml" --server "${SERVER:-127.0.0.1:9000}" --port "${WEB_PORT:-8080}" "$@"
