#!/usr/bin/env bash
# 이 ws 의 Qt Viz — App (시뮬레이터 · 실기 로봇) 에 바로 붙는다. --server 를 여러 번 주면 여러 App.
#   ./run-viz-qt.sh                                   App 하나 127.0.0.1:9000
#   SERVERS="127.0.0.1:9000 127.0.0.1:9001" ./run-viz-qt.sh   (./run-simulators.sh 의 robot1 · robot2)
#   ./run-viz-qt.sh --server pak.local:9000 --server pa23.local:9000
#   그 밖의 인자는 srf-viz 가 읽는다 (--tab 3d|map · --plugins · --screenshot PATH --duration SEC)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="${BUILD_DIR:-$here/build}"
"$here/build.sh" viz-qt
args=()
for server in ${SERVERS:-}; do args+=(--server "$server"); done
[[ ${#args[@]} -eq 0 && " $* " != *" --server "* ]] && args+=(--server 127.0.0.1:9000)
exec "$build/multi_control_viz_qt" --config "$here/artifacts/viz/configs/app.yaml" ${args[@]+"${args[@]}"} "$@"
