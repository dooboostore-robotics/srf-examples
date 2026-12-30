#!/usr/bin/env bash
# 아이폰 하나로 SLAM + 웹 Viz → http://localhost:8091/   (끝내기: Ctrl-C). 인자는 iphone_slam 에 넘긴다 (--no-slam: 점 구름만 본다)
#   폰: SensorStream → Settings › Network (configs/sensor_stream.yaml 의 connection 과 같게) → IMU · RGB 와 Point Cloud (색 있는 지도) 또는 Depth 켜기 → Start Streaming.   PORT=9010 WEB_PORT=8091
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
port="${PORT:-9010}"
web_port="${WEB_PORT:-8091}"
config="${CONFIG:-$here/configs/app.yaml}"  # 폰 두 대: CONFIG=configs/two_phones.yaml ./run-real.sh
"$here/build.sh"
"$here/build/iphone_slam_viz_web" --config "$config" --server "127.0.0.1:$port" --port "$web_port" --bind 127.0.0.1 > /tmp/iphone_slam_viz_web.log 2>&1 &
viz_pid=$!
trap 'kill "$viz_pid" 2> /dev/null || true' EXIT
echo "[iphone-slam] http://localhost:$web_port/"
"$here/build/iphone_slam" --config "$config" --maps "$here/artifacts/maps" --port "$port" "$@"
