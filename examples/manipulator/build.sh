#!/usr/bin/env bash
# 이 프로젝트 빌드의 단일 진입점. 실행 스크립트가 먼저 부른다.
#   ./build.sh [all|real|simulator|compare|swap|twin|tests|viz-web|viz-qt|viz-tui]     JOBS=N 병렬 수
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
flags=()
case "${1:-all}" in
  real) targets="real" ;;
  simulator) targets="simulator" ;;
  compare) targets="compare" ;;
  swap) targets="swap" ;;
  twin) targets="twin_truth twin_calibrate twin_score" ;;
  tests) targets="manipulator_tests" ;;
  viz-web) targets="viz_web" ;;
  viz-qt) targets="viz_qt"; flags=(-DMANIPULATOR_BUILD_VIZ_QT=ON) ;;
  viz-tui) targets="viz_tui"; flags=(-DMANIPULATOR_BUILD_VIZ_TUI=ON) ;;
  all) targets="real simulator compare swap twin_truth twin_calibrate twin_score manipulator_tests viz_web viz_qt viz_tui"; flags=(-DMANIPULATOR_BUILD_VIZ_QT=ON -DMANIPULATOR_BUILD_VIZ_TUI=ON) ;;
  *) echo "usage: ./build.sh [all|real|simulator|compare|swap|twin|tests|viz-web|viz-qt|viz-tui]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release ${flags[@]+"${flags[@]}"} > /dev/null
# shellcheck disable=SC2086
cmake --build "$here/build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target $targets
