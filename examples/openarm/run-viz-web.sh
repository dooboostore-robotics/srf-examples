#!/usr/bin/env bash
# 웹 화면 → http://localhost:8080/   ./run-simulator.sh 나 ./run-robot.sh 에 붙는다. SERVER=127.0.0.1:9000 WEB_PORT=8080
#   로봇의 메시는 ROS 2 에 깔린 패키지에서 읽으므로 (make-config.sh) OpenArm 을 띄운 것과 같은 셸 (install/setup.bash 를 source 한) 에서 부른다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-web
config="$here/artifacts/viz_web.yaml"
"$here/make-config.sh" "$config"
echo "[run-viz-web] http://localhost:${WEB_PORT:-8080}/  (server ${SERVER:-127.0.0.1:9000})"
exec "$here/build/viz_web" --config "$config" --server "${SERVER:-127.0.0.1:9000}" --port "${WEB_PORT:-8080}" "$@"
