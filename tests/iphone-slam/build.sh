#!/usr/bin/env bash
# 이 폴더만의 빌드 (build/). JOBS=N 병렬 수
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build "$here/build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target iphone_slam iphone_slam_viz_web
