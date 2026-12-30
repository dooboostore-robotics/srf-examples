#!/usr/bin/env bash
# 창 두 개: 시뮬레이터 (진짜 노릇, W A S D 로 몬다) 와 twin-meter (다시 만드는 세상 · 지침).  창 하나를 닫거나 Ctrl-C 면 다 끝난다. 로그: artifacts/*.log
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
"$here/build.sh" twin-meter
export TWIN_BUILT=1
mkdir -p "$here/artifacts"
PORT="${PORT:-9000}" "$here/run-simulator.sh" > "$here/artifacts/simulator.log" 2>&1 & simulator=$!
PORT= "$here/run-twin-meter.sh" simulator --server "127.0.0.1:${PORT:-9000}" > "$here/artifacts/twin-meter.log" 2>&1 & twin=$!
trap 'kill $simulator $twin 2> /dev/null || true; wait' EXIT
while kill -0 $simulator 2> /dev/null && kill -0 $twin 2> /dev/null; do sleep 0.5; done
