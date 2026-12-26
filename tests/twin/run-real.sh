#!/usr/bin/env bash
# 실기 app (로봇 위에서): 로봇 담당자가 하는 일은 이것뿐이다.   ./run-real.sh [--name pak] [--lidar /dev/ttyUSB0]   PORT=9000
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" real
exec "$here/build/real" --config "$here/configs/app.yaml" --artifacts "$here/artifacts/real" --port "${PORT:-9000}" "$@"
