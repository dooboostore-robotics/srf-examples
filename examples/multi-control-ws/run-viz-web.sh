#!/usr/bin/env bash
# 이 ws 의 웹 Viz 를 서버로 띄운다 → http://localhost:8080/
#   로봇이 이 PC 의 피어 포트 (기본 9100) 로 붙어 온다 — 로봇의 run.sh 가 SRF_VIZ_SERVER=<이 PC>:9100 으로 붙는다 (꺼졌다 켜져도 1초마다 다시 붙는다)
#   PEER_PORT=9100 WEB_PORT=8080 ./run-viz-web.sh
#   BIND=0.0.0.0 ./run-viz-web.sh         휴대폰 등 다른 기기에서도 (터미널에 나온 주소와 PIN 6 자리). 로봇이 붙는 피어 포트와는 상관없다
#   SERVER=호스트:포트 ./run-viz-web.sh    (선택) 이 PC 가 App 하나에 먼저 붙는다 — 시뮬레이터 확인용
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/build"
"$here/build.sh" viz-web
echo "[run-viz-web] http://localhost:${WEB_PORT:-8080}/  (peer port ${PEER_PORT:-9100}${SERVER:+, server $SERVER})"
exec "$build/multi_control_viz_web" --config "$here/artifacts/viz/configs/app.yaml" ${SERVER:+--server "$SERVER"} --port "${WEB_PORT:-8080}" --bind "${BIND:-127.0.0.1}" --peer-port "${PEER_PORT:-9100}" "$@"
