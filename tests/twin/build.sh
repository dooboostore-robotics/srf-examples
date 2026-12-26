#!/usr/bin/env bash
# 이 ws 빌드의 단일 진입점. 실행 스크립트가 먼저 부른다.
#   ./build.sh [all|real|simulator|twin-meter|viz-web]     JOBS=N 병렬 수
set -euo pipefail
[ -n "${TWIN_BUILT:-}" ] && exit 0  # run-simulator-twin-meter.sh 가 방금 빌드했다: 두 창이 한 폴더에서 같이 빌드하면 서로 깨뜨린다
here="$(cd "$(dirname "$0")" && pwd)"
case "${1:-all}" in
  real) targets="real" ;;
  simulator) targets="simulator" ;;
  twin-meter) targets="twin_meter" ;;
  viz-web) targets="viz_web" ;;
  all) targets="real simulator twin_meter viz_web" ;;
  *) echo "usage: ./build.sh [all|real|simulator|twin-meter|viz-web]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
# shellcheck disable=SC2086
cmake --build "$here/build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target $targets
