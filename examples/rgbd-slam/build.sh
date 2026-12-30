#!/usr/bin/env bash
# 이 ws 빌드의 단일 진입점 (examples/recycling-ws/build.sh 와 같은 꼴). 실행 스크립트 (run-*.sh · sim.sh) 가 먼저 불러 최신 바이너리를 보장한다.
#   ./build.sh              전부
#   ./build.sh simulator    rgbd_slam_simulator (Qt)
#   ./build.sh viz-web      rgbd_slam_viz_web
#   ./build.sh real         rgbd_slam_real + rgbd_slam_phone_align (실기 D435 — librealsense2 가 있어야 한다. LIBREALSENSE_ROOT=<설치 폴더> 로 자리를 준다)
#   ./build.sh tests        rgbd_slam + rgbd_slam_real_test (ctest: ./run-tests.sh) + rgbd_slam_walk_check + rgbd_slam_merge_check
#   ./build.sh replay       rgbd_slam_replay (재생 벤치 — bench.sh) + rgbd_slam_visual_replay (색 영상만의 odom — visual-real.sh)
#   JOBS=N  빌드 병렬 수 (기본 nproc)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/build"
case "${1:-all}" in
  simulator) targets="rgbd_slam_simulator" ;;
  viz-web) targets="rgbd_slam_viz_web" ;;
  real) targets="rgbd_slam_real rgbd_slam_phone_align" ;;
  tests) targets="rgbd_slam rgbd_slam_real_test rgbd_slam_walk_check rgbd_slam_merge_check" ;;
  replay) targets="rgbd_slam_replay rgbd_slam_visual_replay" ;;
  all) targets="rgbd_slam_simulator rgbd_slam_viz_web rgbd_slam rgbd_slam_real_test rgbd_slam_walk_check rgbd_slam_merge_check rgbd_slam_replay rgbd_slam_visual_replay rgbd_slam_phone_align" ;;
  *) echo "usage: ./build.sh [simulator|viz-web|real|tests|replay|all]" >&2; exit 2 ;;
esac
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release ${LIBREALSENSE_ROOT:+-DREALSENSE_SRF_LIBREALSENSE_ROOT="$LIBREALSENSE_ROOT"} > /dev/null
# shellcheck disable=SC2086
cmake --build "$build" -j"${JOBS:-$(nproc)}" --target $targets
