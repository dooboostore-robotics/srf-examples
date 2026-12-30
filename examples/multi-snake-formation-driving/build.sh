#!/usr/bin/env bash
# ./build.sh [all|robot|simulator|viz-web|tests]     JOBS=N (default: all cores)   BUILD_DIR=<folder> (default ./build)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="${BUILD_DIR:-$here/build}"
case "${1:-all}" in
  simulator) targets="snake_formation_simulator" ;;
  viz-web) targets="snake_formation_viz_web" ;;
  tests) targets="snake_formation_tests" ;;
  robot) targets="snake_formation_robot" ;;
  all) targets="snake_formation_robot snake_formation_simulator snake_formation_viz_web" ;;
  *) echo "usage: ./build.sh [all|robot|simulator|viz-web|tests]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release -DSNAKE_FORMATION_ROBOT_ONLY="${ROBOT_ONLY:-OFF}" > /dev/null  # ROBOT_ONLY=ON: on a robot, without Qt
# shellcheck disable=SC2086
cmake --build "$build" -j"${JOBS:-$(nproc)}" --target $targets
