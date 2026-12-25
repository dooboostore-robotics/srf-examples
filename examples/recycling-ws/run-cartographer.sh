#!/usr/bin/env bash
# PC 에서 cartographer (SLAM · 위치 잡기) 만 돌려 로봇에 붙는다 — 로봇 (Pi 4) CPU 를 아낀다.
#   로봇은 SRF_RECYCLING_WS_SLAM_REMOTE=1 로 켠다:  SRF_RECYCLING_WS_SLAM_REMOTE=1 SRF_RECYCLING_WS_SLAM_SENSORS=camera ./run.sh --slam
#   ./run-cartographer.sh --server 127.0.0.1:9100 [--slam]   — viz-web 게이트웨이 (run-viz-web.sh) 를 거친다: 로봇은 점 구름을 PC 로 한 번만 보낸다
#     (pak.local:9000 에 바로 붙으면 viz 와 둘로 보내 와이파이가 막혔다: rtt 3.9 s · 1 만 장 버림, 실기 2026-12-18)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=paths.sh
source "$here/paths.sh"

"$here/build.sh" simulator
exec "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_cartographer" --config "$here/configs/app.yaml" "$@"
