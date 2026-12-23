#!/usr/bin/env bash
# 이 ws 빌드의 단일 진입점 (multi-control-ws/build.sh 와 같은 꼴). 실행 스크립트가 먼저 부른다.
#   ./build.sh [all|simulator|twin|viz-web|robot|tests|tools]     JOBS=N  BUILD_DIR=<폴더>
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="${BUILD_DIR:-$here/build}"
case "${1:-all}" in
  simulator) targets="physical_ai_simulator" ;;
  twin) targets="physical_ai_truth physical_ai_twin physical_ai_twin_calibrate physical_ai_twin_score" ;;
  viz-web) targets="physical_ai_viz_web" ;;
  robot) targets="physical_ai_robot" ;;
  tests) targets="physical_ai_tests" ;;
  tools) targets="physical_ai_set physical_ai_trial physical_ai_replay" ;;
  all) targets="physical_ai_simulator physical_ai_viz_web physical_ai_robot physical_ai_tests physical_ai_set physical_ai_trial physical_ai_replay physical_ai_truth physical_ai_twin physical_ai_twin_calibrate physical_ai_twin_score" ;;
  *) echo "usage: ./build.sh [all|simulator|twin|viz-web|robot|tests|tools]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release > /dev/null
# shellcheck disable=SC2086
cmake --build "$build" -j"${JOBS:-$(nproc)}" --target $targets
