#!/usr/bin/env bash
# 터미널 화면: 앱 (./run-simulator.sh · ./run-real.sh) 에 붙는다. SERVER=127.0.0.1:9000. 엔진 로그: /tmp/srf_viz_tui.log
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-tui
exec "$here/build/viz_tui" --server "${SERVER:-127.0.0.1:9000}" "$@"
