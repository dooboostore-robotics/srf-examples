#!/usr/bin/env bash
# Qt 화면: 앱 (./run-simulator.sh · ./run-real.sh) 에 붙는다. SERVER=127.0.0.1:9000. 그 밖의 인자는 srf-viz 가 읽는다 (--tab 3d · --plugins · --screenshot PATH --duration SEC)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-qt
exec "$here/build/viz_qt" --config "$here/configs/app.yaml" --server "${SERVER:-127.0.0.1:9000}" "$@"
