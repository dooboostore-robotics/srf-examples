#!/usr/bin/env bash
# 시험 (로봇 · 창 없이): 만든 스캔 · 점구름으로 2D · 3D 지도
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" tests
ctest --test-dir "$here/build" --output-on-failure
