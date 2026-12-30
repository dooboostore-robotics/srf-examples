#!/usr/bin/env bash
# 이 프로젝트 빌드의 단일 진입점. 실행 스크립트가 먼저 부른다.
#   ./build.sh [all|robot|simulator|viz-web|viz-qt|viz-tui|move|lifecycle|tests]     JOBS=N 병렬 수.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
flags=()
case "${1:-all}" in
  simulator) targets="simulator" ;;
  robot) targets="robot" ;;
  viz-web) targets="viz_web" ;;
  viz-qt) targets="viz_qt"; flags=(-DOPENARM_BUILD_VIZ_QT=ON) ;;
  viz-tui) targets="viz_tui"; flags=(-DOPENARM_BUILD_VIZ_TUI=ON) ;;
  move) targets="move" ;;
  lifecycle) targets="lifecycle" ;;
  tests) targets="openarm_tests"; flags=(-DOPENARM_BUILD_VIZ_QT=ON -DOPENARM_BUILD_VIZ_TUI=ON) ;;
  all) targets="robot simulator viz_web move lifecycle openarm_tests viz_qt viz_tui"; flags=(-DOPENARM_BUILD_VIZ_QT=ON -DOPENARM_BUILD_VIZ_TUI=ON) ;;
  *) echo "usage: ./build.sh [all|robot|simulator|viz-web|viz-qt|viz-tui|move|lifecycle|tests]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release ${flags[@]+"${flags[@]}"} > /dev/null
# shellcheck disable=SC2086
cmake --build "$here/build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target $targets
