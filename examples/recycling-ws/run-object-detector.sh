#!/usr/bin/env bash
# PC 에서 object-detector 를 빌드/실행해 로봇 (기본: 같은 PC 의 시뮬레이터 127.0.0.1:9000) 에 붙는다.
#   로봇이 내는 토픽만으로 세계를 다시 만든다 (시뮬 ↔ 실기 괴리). 로봇 (Pi 4) 에서는 돌리지 않는다.
#   ./run-object-detector.sh
#   ./run-object-detector.sh --server pak.local:9000
#   ./run-object-detector.sh --server 127.0.0.1:9100   # 실기: viz-web (run-viz-web.sh) 을 거쳐 — 로봇은 점구름을 PC 로 한 번만 보낸다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=paths.sh
source "$here/paths.sh"

"$here/build.sh" simulator
exec "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_object_detector" --config "$here/configs/app.yaml" "$@"
