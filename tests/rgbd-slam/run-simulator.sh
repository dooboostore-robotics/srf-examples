#!/usr/bin/env bash
# 손에 든 RealSense 시뮬레이터를 띄운다 (진실 화면 창 · 로봇 포트 9000, --headless 면 창 없이). 지도는 ./run-viz-web.sh → http://localhost:8080/
#   ./run-simulator.sh                      사람이 큰 사무실 (office, 30 x 18 m) 을 한 바퀴씩 계속 걷는다
#   ./run-simulator.sh --walk once          한 바퀴 걷고 멈춘다      --walk off  걷지 않는다 (Viz 텔레옵 · 창의 키보드로 직접)
#   ./run-simulator.sh --no-visual          시각 오도메트리를 끄고 depth 매칭만 (비교용)     --speed-walk 0.6  걷는 속도 (m/s)
#   ./run-simulator.sh --speed 2            배속      --world coworking | maze | classroom   다른 월드 (configs/worlds 의 파일, 그 월드의 길로 걷는다)
#   웹 Viz 도 같이: ./run-simulator-vizweb.sh      끝내기: ./stop-simulator.sh
#   PORT=9000 MAPS=<폴더> (기본 ./artifacts/maps — 지도 패널에서 저장하면 여기에 map.yaml · map.pgm · surface.ply)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/../build"
"$here/build.sh" simulator
exec "$build/rgbd-slam/rgbd_slam_simulator" --port "${PORT:-9000}" --maps "${MAPS:-$here/artifacts/maps}" --config "$here/configs/app.yaml" "$@"
