#!/usr/bin/env bash
# 짓는 곳은 여기 하나. 실행 스크립트가 먼저 부른다.   ./build.sh [all|leader|real|simulator|viz-web]     JOBS=N
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
case "${1:-all}" in
  leader) targets="swarm_leader srf_cli" ;;
  real) targets="swarm_drone srf_cli" ;;
  simulator) targets="swarm_simulator srf_cli" ;;
  viz-web) targets="swarm_viz_web srf_cli" ;;
  all) targets="swarm_leader swarm_drone swarm_order swarm_simulator swarm_viz_web swarm_tests srf_cli" ;;
  *) echo "usage: ./build.sh [all|leader|real|simulator|viz-web]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
# shellcheck disable=SC2086
cmake --build "$here/build" -j"${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}" --target $targets
"$here/make-keys.sh"
