#!/usr/bin/env bash
# 시뮬레이터 (진실 화면 창) 와 웹 Viz 를 함께 띄운다 → http://localhost:8080/   (끝내기: Ctrl-C 또는 ./stop-simulator.sh)
#   ./run-simulator-vizweb.sh
#   ./run-simulator-vizweb.sh --robot drone-lidar
#   PORT=9000 WEB_PORT=8080 MAPS=<폴더>   로그: /tmp/points_map_surface_simulator.log · /tmp/points_map_surface_viz_web.log
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/../build"
port="${PORT:-9000}"
web_port="${WEB_PORT:-8080}"
"$here/build.sh" simulator
"$here/build.sh" viz-web

sim_pid=""
viz_pid=""
cleanup() {
  [[ -n "$viz_pid" ]] && kill "$viz_pid" 2>/dev/null || true
  [[ -n "$sim_pid" ]] && kill "$sim_pid" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

"$build/points-map-surface/points_map_surface_simulator" --config "$here/configs/app.yaml" --port "$port" --maps "${MAPS:-$here/artifacts/maps}" "$@" > /tmp/points_map_surface_simulator.log 2>&1 &
sim_pid=$!
for _ in $(seq 1 150); do (exec 3<>"/dev/tcp/127.0.0.1/$port") 2>/dev/null && break; sleep 0.2; done  # 로봇 포트가 열릴 때까지

echo "[run-simulator-vizweb] http://localhost:$web_port/  (simulator 127.0.0.1:$port)"
viz_args=()
[[ " $* " == *" drone"* ]] && viz_args+=(--drone)  # --robot drone · drone-lidar 면 드론용 teleop
"$build/points-map-surface/points_map_surface_viz_web" --config "$here/configs/app.yaml" --server "127.0.0.1:$port" --port "$web_port" ${viz_args[@]+"${viz_args[@]}"} > /tmp/points_map_surface_viz_web.log 2>&1 &
viz_pid=$!

status=0
wait "$sim_pid" || status=$?
cleanup
exit "$status"
