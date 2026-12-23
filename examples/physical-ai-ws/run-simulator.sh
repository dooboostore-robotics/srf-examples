#!/usr/bin/env bash
# 시뮬레이터: leader :9000 · follower :9001 (진실 화면 창). 인자는 그대로 넘긴다
#   ./run-simulator.sh --hand arm                     가짜 손이 팔만으로 집기 한 번
#   ./run-simulator.sh --hand approach --record run.mcap    밀고 와서 집기 + 녹화
#   ./run-simulator.sh --headless                     창 없이.   끝내기: Ctrl-C 또는 ./stop-simulator.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"${here}/build.sh" simulator
exec "$here/build/physical_ai_simulator" --artifacts "$here/artifacts" "$@"
