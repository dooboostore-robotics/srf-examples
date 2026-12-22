#!/usr/bin/env bash
# 이 ws 의 Qt Viz — 로봇 (시뮬레이터 · 실기) 에 바로 붙는다. --robot 을 여러 번 주면 여러 대.
#   ./run-viz-qt.sh                                   로봇 하나 127.0.0.1:9000
#   ROBOTS="127.0.0.1:9000 127.0.0.1:9001" ./run-viz-qt.sh   (./run-simulators.sh 의 robot1 · robot2)
#   ./run-viz-qt.sh --robot pak.local:9000 --robot pa23.local:9000
#   그 밖의 인자는 srf-viz 가 읽는다 (--tab 3d|map · --plugins · --screenshot PATH --duration SEC)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="${BUILD_DIR:-$here/build}"
"$here/build.sh" viz-qt
args=()
for robot in ${ROBOTS:-}; do args+=(--robot "$robot"); done
[[ ${#args[@]} -eq 0 && " $* " != *" --robot "* ]] && args+=(--robot 127.0.0.1:9000)
exec "$build/multi_control_viz_qt" --config "$here/artifacts/viz/configs/app.yaml" ${args[@]+"${args[@]}"} "$@"
