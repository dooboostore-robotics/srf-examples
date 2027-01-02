#!/usr/bin/env bash
# The app in the simulator.   ./run-simulator.sh [--headless]     WORLD=file PORT=9000     Ctrl-C stops it
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
exec "$here/build/chameleon_simulator" --config "$here/configs/app.yaml" --world "${WORLD:-$here/configs/simulator/worlds/room.yaml}" --artifacts "$here/artifacts" --port "${PORT:-9000}" "$@"
