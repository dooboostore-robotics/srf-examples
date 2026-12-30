#!/usr/bin/env bash
# 이 ws 빌드의 단일 진입점 (examples/recycling-ws/build.sh 와 같은 꼴). 실행 스크립트 (run-*.sh · sim.sh) 가 먼저 불러 최신 바이너리를 보장한다.
#   ./build.sh              전부
#   ./build.sh simulator    points_map_surface_simulator (Qt)
#   ./build.sh viz-web      points_map_surface_viz_web
#   ./build.sh tests        points_map_surface (ctest) + points_map_surface_sim_check
#   JOBS=N  빌드 병렬 수 (기본 nproc)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/build"
case "${1:-all}" in
  simulator) targets="points_map_surface_simulator" ;;
  viz-web) targets="points_map_surface_viz_web" ;;
  tests) targets="points_map_surface points_map_surface_sim_check" ;;
  all) targets="points_map_surface_simulator points_map_surface_viz_web points_map_surface points_map_surface_sim_check" ;;
  *) echo "usage: ./build.sh [simulator|viz-web|tests|all]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release > /dev/null
# shellcheck disable=SC2086
cmake --build "$build" -j"${JOBS:-$(nproc)}" --target $targets
