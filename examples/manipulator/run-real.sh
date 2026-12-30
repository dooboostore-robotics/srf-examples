#!/usr/bin/env bash
# 실기 app: 팔 (OpenCR) 과 손목 RealSense 가 꽂힌 컴퓨터에서.   ./run-real.sh [--opencr /dev/opencr] [--serial REALSENSE]   PORT=9000
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" real
exec "$here/build/real" --config "$here/configs/app.yaml" --artifacts "$here/artifacts/real" --port "${PORT:-9000}" "$@"
