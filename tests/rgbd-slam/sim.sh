#!/usr/bin/env bash
# 손에 든 RealSense 시뮬레이터를 실기처럼 띄우고 (창 없이) walk_check 가 붙어, 사람이 사무실을 걷는 동안 SLAM 위치 오차를 잰다.
#   ./sim.sh                       120 초 (벽시계) 걷는다. 지도는 임시 폴더에 저장하고 지운다 (KEEP=1 이면 남긴다). 로그: $LOG (기본 /tmp/rgbd-slam)
#   SECONDS_TO_WALK=300 ./sim.sh   재는 시간      SIM_ARGS="--no-visual --speed 2" ./sim.sh   시뮬레이터에 넘기는 인자 (비교용)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/../build"
"$here/build.sh" simulator > /dev/null
"$here/build.sh" tests > /dev/null
port="${PORT:-9310}"
log="${LOG:-/tmp/rgbd-slam}"
mkdir -p "$log"
maps="$(mktemp -d)"

# shellcheck disable=SC2086
"$build/rgbd-slam/rgbd_slam_simulator" --port "$port" --maps "$maps" --headless --config "$here/configs/app.yaml" ${SIM_ARGS:-} > "$log/simulator.log" 2>&1 &
pid=$!
cleanup() {
  kill "$pid" 2> /dev/null || true
  wait 2> /dev/null || true
  [ -n "${KEEP:-}" ] && echo "지도: $maps" || rm -rf "$maps"
}
trap cleanup EXIT

status=0
# shellcheck disable=SC2086
"$build/rgbd-slam/rgbd_slam_walk_check" --server "127.0.0.1:$port" --seconds "${SECONDS_TO_WALK:-120}" ${CHECK_ARGS:-} || status=$?
exit $status
