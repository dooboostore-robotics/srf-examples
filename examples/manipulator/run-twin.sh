#!/usr/bin/env bash
# twin: 숨긴 물리값의 팔 ("진짜") 을 움직여 녹화하고, 녹화만 보고 물리값을 찾은 뒤, 안 쓴 동작으로 채점한다 (창 없이 2 – 3 분)
#   ./run-twin.sh [--seed 1]      seed 마다 다른 팔. 결과는 artifacts/twin/1/{found.yaml,report.txt,score.txt}
#   ./run-simulator.sh --physics artifacts/twin/1/found.yaml      찾은 팔로 시뮬레이터를 켠다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
seed=1
case "${1:-}" in
  "") ;;
  -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
  --seed) seed="${2:?[run-twin] --seed 뒤에 값이 없다}" ;;
  *) echo "[run-twin] 모르는 인자: $1" >&2; exit 2 ;;
esac
"$here/build.sh" twin
bin="$here/build" config="$here/configs/app.yaml" out="$here/artifacts/twin/$seed" answers="$here/artifacts/twin/answers/$seed"  # answers: 채점만 읽는다
mkdir -p "$out"
log="$out/log.txt"
: > "$log"
step() { "$@" 2>> "$log" || { echo "[run-twin] 실패 (기록: $log)" >&2; grep -aE "^\[(truth|calibrate|score)\]" "$log" >&2 || true; exit 1; }; }
for motion in arm check; do step "$bin/twin_truth" --config "$config" --seed "$seed" --answers "$answers" --motion $motion --record "$out/$motion.mcap" >> "$log"; done
step "$bin/twin_calibrate" --config "$config" --arm "$out/arm.mcap" --out "$out" > /dev/null
cat "$out/report.txt"
step "$bin/twin_score" --config "$config" --recording "$out/check.mcap" --found "$out/found.yaml" --answers "$answers" | tee "$out/score.txt"
