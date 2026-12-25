#!/usr/bin/env bash
# 이 ws 의 웹 Viz 를 띄워 시뮬레이터 (기본 127.0.0.1:9000) 에 붙인다 → http://localhost:8080/
#   지도 탭: 2D 지도 · 로봇 · 텔레옵 · SLAM 패널 (저장)      3D 탭: 3D 지도 (map_surface 색 점)
#   SERVER=호스트:포트 WEB_PORT=8080      ./run-viz-web.sh --drone   드론용 teleop (옆 · 위아래)
#   ./run-viz-web.sh --bind 0.0.0.0        휴대폰 등 다른 기기에서도 (터미널에 나온 주소와 PIN 6 자리)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/../build"
"$here/build.sh" viz-web
echo "[run-viz-web] http://localhost:${WEB_PORT:-8080}/  (server ${SERVER:-127.0.0.1:9000})"
exec "$build/rgbd-slam/rgbd_slam_viz_web" --server "${SERVER:-127.0.0.1:9000}" --port "${WEB_PORT:-8080}" "$@"
