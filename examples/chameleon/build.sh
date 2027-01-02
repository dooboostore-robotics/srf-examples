#!/usr/bin/env bash
# The one way to build. The run scripts call it first.   ./build.sh [all|real|simulator|viz-web|tests]     JOBS=N
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
case "${1:-all}" in
  real) targets="chameleon_real" ;;
  simulator) targets="chameleon_simulator" ;;
  viz-web) targets="chameleon_viz_web" ;;
  tests) targets="chameleon_tests" ;;
  all) targets="chameleon_real chameleon_simulator chameleon_viz_web srf_cli" ;;
  *) echo "usage: ./build.sh [all|real|simulator|viz-web|tests]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
# shellcheck disable=SC2086
cmake --build "$here/build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target $targets
