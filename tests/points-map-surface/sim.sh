#!/usr/bin/env bash
# 이 ws 의 시뮬레이터를 실기처럼 띄우고 sim_check 가 붙어 몰고 · 보고 · 저장한다 (창 없이, 자동 확인).
#   ./sim.sh                 지도는 임시 폴더에 저장하고 지운다 (KEEP=1 이면 남긴다). 로그: $LOG (기본 /tmp/points-map-surface)
#   POINTS_TOPIC= ./sim.sh   비교용: cartographer 가 points 를 안 쓴다 (터틀봇의 라이다만)
#   SIM_ROBOT=drone ./sim.sh · SIM_ROBOT=drone-lidar ./sim.sh   드론 (카메라만 · 3D 라이다 + 카메라)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/../build"
"$here/build.sh" simulator > /dev/null
"$here/build.sh" tests > /dev/null
port="${PORT:-9310}"
log="${LOG:-/tmp/points-map-surface}"
mkdir -p "$log"
maps="$(mktemp -d)"
points_topic="${POINTS_TOPIC-points}"  # 안 주면 로봇의 기본 (터틀봇 · 드론: points, drone-lidar: lidar/points)

"$build/points-map-surface/points_map_surface_simulator" --port "$port" --maps "$maps" --robot "${SIM_ROBOT:-turtlebot}" ${POINTS_TOPIC+--points-topic "$POINTS_TOPIC"} --headless > "$log/simulator.log" 2>&1 &
pid=$!
cleanup() {
  kill "$pid" 2> /dev/null || true
  wait 2> /dev/null || true
  [ -n "${KEEP:-}" ] && echo "지도: $maps" || rm -rf "$maps"
}
trap cleanup EXIT

status=0
"$build/points-map-surface/points_map_surface_sim_check" --server "127.0.0.1:$port" --maps "$maps" || status=$?

# cartographer 가 points 를 실제로 받았나 (로봇 프로세스 안의 일이라 로그로 본다)
if [ -z "$points_topic" ]; then
  echo "       (cartographer 는 라이다만 썼다)"
elif grep -q "Cartographer: points 첫 장" "$log/simulator.log"; then
  echo "[ OK ] cartographer 가 points 를 받았다: $(grep -m1 -o "points 첫 장.*" "$log/simulator.log")"
else
  echo "[FAIL] cartographer 가 points 를 못 받았다 ($log/simulator.log)"
  status=1
fi
exit $status
