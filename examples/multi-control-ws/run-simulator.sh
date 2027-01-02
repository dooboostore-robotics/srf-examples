#!/usr/bin/env bash
# 이 ws 의 시뮬레이터를 띄운다 (진실 화면 창 · 로봇 포트 9000, --headless 면 창 없이). 지도는 ./run-viz-web.sh → http://localhost:8080/
#   ./run-simulator.sh                      월드 파일 (configs/simulator/worlds/room.yaml) 의 로봇들. --world arena | town | 파일.yaml
#   ./run-simulator.sh --robot turtlebot               터틀봇 하나 (2D 라이다 + 카메라): scan + points 로 지도를 만든다
#   ./run-simulator.sh --robot turtlebot-camera        터틀봇에서 2D 라이다를 뺀 것 (RealSense 만)
#   ./run-simulator.sh --robot turtlebot-manipulator   터틀봇 + 팔 (2D 라이다 + 손목 카메라, 패널의 슬라이더로 팔을 움직인다)
#   ./run-simulator.sh --robot drone        드론 (카메라만)            --robot drone-lidar  드론 (3D 라이다 + 카메라)      --altitude 0.3
#   ./run-simulator.sh --points-topic ""    비교용: 라이다만
#   ./run-simulator.sh --points-min-height 0.05 --points-max-height 0.5    3D 점 중 2D 지도의 장애물이 되는 높이 구간 (m)
#   개발 중이라 보안을 끈다 (--security off: 누구나 붙는다)
#   웹 Viz 도 같이: ./run-simulator-vizweb.sh      끝내기: ./stop-simulator.sh
#   PORT=9000 ARTIFACTS=<폴더> (기본 ./artifacts — 로봇 파일은 그 아래 <로봇 이름>/, 지도는 <로봇 이름>/maps: 지도 패널에서 저장하면 map.yaml · map.pgm · surface.ply)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="$here/build"
"$here/build.sh" simulator
[[ " $* " == *" --config "* ]] || set -- --config "$here/configs/app.yaml" "$@"
exec "$build/multi_control_simulator" --security off --port "${PORT:-9000}" --artifacts "${ARTIFACTS:-$here/artifacts}" "$@"
