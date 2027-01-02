#!/usr/bin/env bash
# The lab with its three robots. They connect to the control room (./run-viz-web.sh) on this computer
#   VIZ_SERVER=127.0.0.1:9100 PORT0=9000 ./run-simulator.sh [--headless] [--speed 1]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
exec "${BUILD_DIR:-$here/build}/snake_formation_simulator" --config "$here/configs/app.yaml" --world "$here/configs/simulator/worlds/lab.yaml" \
  --server "${VIZ_SERVER-127.0.0.1:9100}" --port "${PORT0:-9000}" --artifacts "$here/artifacts" "$@"
