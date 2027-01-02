#!/usr/bin/env bash
# twin-meter app: 켜져 있는 로봇에 붙어 감각만 받고, 로봇을 움직여 보며 그 몸과 세상을 알아낸다 (화면의 "움직여 봐" 를 눌러야 움직인다. Space = 멈춤). 로봇보다 먼저 켜도 된다 (켜지면 저절로 붙는다)
#   ./run-twin-meter.sh                      시뮬레이터 app (./run-simulator.sh)
#   ./run-twin-meter.sh real 로봇:9000       실기 app (로봇에서 ./run-real.sh)
#   ./run-twin-meter.sh iphone               아이폰 (examples/iphone-slam 의 ./run-real.sh) — 아직 안 된다: 라이다 (scan) 가 없어 자리를 못 잡는다
#   뒤의 인자는 twin-meter 에 넘긴다 (--record: 받은 그대로 녹화).   PORT=9300 을 주면 viz 가 붙을 문을 연다 (안 주면 닫혀 있다)
#   남기는 것: artifacts/twin-meter/<날짜_시각>/ (world/world.yaml · maps/ · surface.ply · guide.yaml · robot.urdf · real.mcap). ./run-simulator.sh --measured last 가 불러와 돌린다. 집 · 사무실이 담기니 git 에 올리지 않는다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
target="${1:-simulator}"
[ $# -gt 0 ] && shift
[ -f "$here/configs/twin-meter/$target.yaml" ] || { echo "usage: ./run-twin-meter.sh [simulator|real HOST:PORT|iphone] [...]" >&2; exit 2; }
server=()
robot=(--robot-world "$here/configs/simulator/worlds/robot.yaml")   # 내보내는 월드에 넣을 로봇
[ "$target" = iphone ] && robot=()
if [ "$target" = real ]; then
  [ $# -gt 0 ] || { echo "로봇의 주소를 준다: ./run-twin-meter.sh real 로봇:9000" >&2; exit 2; }
  server=(--server "$1"); shift
fi
"$here/build.sh" twin-meter
exec "$here/build/twin_meter" --config "$here/configs/twin-meter/$target.yaml" --out "$here/artifacts/twin-meter" --simulator "$here/run-simulator.sh" ${PORT:+--port "$PORT"} ${robot[@]+"${robot[@]}"} ${server[@]+"${server[@]}"} "$@"
