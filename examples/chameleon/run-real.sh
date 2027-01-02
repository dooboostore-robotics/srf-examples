#!/usr/bin/env bash
# The app on the robot.   ./run-real.sh [--front /dev/opencr_front] [--rear /dev/opencr_rear]     PORT=9000     Ctrl-C stops it
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" real
exec "$here/build/chameleon_real" --config "$here/configs/app.yaml" --artifacts "$here/artifacts" --port "${PORT:-9000}" "$@"
