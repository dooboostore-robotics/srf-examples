#!/usr/bin/env bash
# 시뮬레이터 app (창 없이, 로봇 포트 9700). 화면은 ./run-viz-web.sh → http://localhost:8080/      끝내기: Ctrl-C 또는 ./stop-simulator.sh
#   ./run-simulator.sh [--items N] [--obstacles N] [--seed 42] [--speed 1] [--relay]      PORT=9700
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
exec "$here/build/rl_recycling" --port "${PORT:-9700}" "$@"
