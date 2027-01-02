#!/usr/bin/env bash
# 시뮬레이터 하나에 로봇 여러 대 (월드 하나 — 로봇끼리 부딪히고 서로의 라이다 · 카메라에 보인다). 로봇마다 App 하나: 앱 이름 = 로봇 이름, 포트는 9000 부터 하나씩.
#   ./run-simulators.sh                                  configs/simulator/worlds/room.yaml 의 로봇들 (robot1 · robot2), 창을 띄운다. --world arena | town | 파일.yaml
#   ROBOTS="t1:turtlebot,t2:turtlebot@1.5;0;3.14,d1:drone@0;1.5" ./run-simulators.sh
#   ./run-simulators.sh --headless                       창 없이 (로그 artifacts/logs/simulators.log)
# 실기 로봇처럼 viz 서버 (기본 이 PC 의 :9100 — ./run-viz-web.sh) 로 붙어 간다. SRF_VIZ_SERVER= 로 비우면 안 붙는다.  끝내기: ./stop-simulator.sh
#   파일: 로봇마다 artifacts/<이름>/ (지도는 그 아래 maps — 로봇마다 자기 디스크처럼). viz 중앙 서버 (App 이름 viz) 는 artifacts/viz
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
export SRF_VIZ_SERVER="${SRF_VIZ_SERVER-127.0.0.1:9100}"
robots=(${ROBOTS:+--robots "$ROBOTS"})  # 없으면 월드 파일의 로봇
echo "[run-simulators] ${ROBOTS:-월드 파일의 로봇} → :${PORT0:-9000}~ (viz 서버 ${SRF_VIZ_SERVER:-없음})"
[[ " $* " == *" --config "* ]] || set -- --config "$here/configs/app.yaml" "$@"
exec "$here/build/multi_control_simulator" --security off ${robots[@]+"${robots[@]}"} --port "${PORT0:-9000}" --artifacts "$here/artifacts" "$@"
