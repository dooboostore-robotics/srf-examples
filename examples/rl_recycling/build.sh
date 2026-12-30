#!/usr/bin/env bash
# 이 ws 빌드의 단일 진입점. 실행 스크립트가 먼저 부른다.
#   ./build.sh [all|simulator|object-detector|viz-web|tests|tools]     JOBS=N 병렬 수
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/build"
case "${1:-all}" in
  simulator) targets="rl_recycling" ;;
  object-detector) targets="rl_recycling_object_detector" ;;
  viz-web) targets="rl_recycling_viz_web" ;;
  tests) targets="rl_recycling_tests" ;;
  tools) targets="rl_recycling_trial" ;;
  all) targets="rl_recycling rl_recycling_object_detector rl_recycling_viz_web rl_recycling_tests rl_recycling_trial" ;;
  *) echo "usage: ./build.sh [all|simulator|object-detector|viz-web|tests|tools]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release > /dev/null
# shellcheck disable=SC2086
cmake --build "$build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target $targets
