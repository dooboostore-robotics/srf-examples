#!/usr/bin/env bash
# 시뮬레이터 app (실기 노릇). 창에서 W A S D 로 몰고, 마우스로 상자와 로봇을 옮기고 기울이고, 줄자 (M) 로 바닥을 잰다
#   ./run-simulator.sh                                방 (configs/simulator/worlds/room.yaml). WORLD=파일 로 다른 월드
#   ./run-simulator.sh --measured last                twin-meter 가 가장 나중에 잰 세상과 몸. 그때 잰 것은 --measured 2026-12-26_15-30-00
#   ./run-simulator.sh [--speed 2] [--headless]       PORT=9000
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
measurements=(--measurements "$here/artifacts/twin-meter")
exec "$here/build/simulator" --config "$here/configs/app.yaml" --artifacts "$here/artifacts/simulator" --world "${WORLD:-$here/configs/simulator/worlds/room.yaml}" "${measurements[@]}" --port "${PORT:-9000}" "$@"
