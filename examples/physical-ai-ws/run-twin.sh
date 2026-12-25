#!/usr/bin/env bash
# 두 창을 나란히: 왼쪽 "진짜" (숨긴 물리값의 시뮬, :9310) · 오른쪽 "복제" (:9311, 진짜와 같은 명령 + 차이 숫자)
#   ./run-twin.sh                          왼쪽 창에서 W A S D · 팔 슬라이더로 몬다. 처음 한 번은 맞추기를 한다 (8 분쯤, 녹화 → 물리값)
#   ./run-twin.sh --seed 102               다른 진짜 (숨긴 값이 다르다)
#   ./run-twin.sh --demo approach          5 초 뒤 저절로 다가가서 집는다 (curve 는 굽은 길)
#   ./run-twin.sh --server HOST:PORT --found FILE.yaml    진짜 로봇의 App 에 복제 창만 붙인다 (목록의 App 만 받는 로봇이면 --server-key KEY, 내 비밀키는 복제의 app.yaml)
# 끝내기: 두 창 가운데 하나를 닫거나 Ctrl-C
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
seed=101 demo="" robot="" found="" key=()
while [ $# -gt 0 ]; do
  [ $# -ge 2 ] || { echo "[run-twin] $1 뒤에 값이 없다" >&2; exit 2; }
  case "$1" in
    --seed) seed="$2" ;;
    --demo) demo="$2" ;;
    --server) robot="$2" ;;
    --found) found="$2" ;;
    --server-key) key=(--server-key "$2") ;;
    *) echo "[run-twin] 모르는 인자: $1" >&2; exit 2 ;;
  esac
  shift 2
done
"$here/build.sh" twin
bin="$here/build" truth="$here/artifacts/truth" twin="$here/artifacts/twin"
if [ -n "$robot" ]; then
  [ -n "$found" ] || { echo "[run-twin] --server 에는 --found FILE.yaml 도 준다" >&2; exit 2; }
  exec "$bin/physical_ai_twin" --found "$found" --server "$robot" "${key[@]}" --config "$twin/configs/app.yaml"
fi
if [ -z "$found" ]; then
  found="$twin/found/$seed/found.yaml"
  if [ ! -f "$found" ]; then
    echo "[run-twin] 씨 $seed 의 맞춘 값이 없다: 맞추기 동작을 녹화하고 물리값을 찾는다 (8 분쯤)"
    mkdir -p "$twin/runs/$seed"
    log="$twin/runs/$seed/log.txt"
    : > "$log"
    run="$twin/runs/$seed/$(date +%Y%m%d-%H%M%S)"  # 녹화는 덮어쓰지 않는다: 다시 맞추면 새 이름
    for motion in arm base; do "$bin/physical_ai_truth" --seed "$seed" --answers "$truth/answers/$seed" --motion $motion --record "$run-$motion.mcap" >> "$log" 2>&1 || { tail -3 "$log" >&2; exit 1; }; done
    "$bin/physical_ai_twin_calibrate" --robot "truth-$seed" --arm "$run-arm.mcap" --base "$run-base.mcap" --out "$twin/found/$seed" 2>> "$log" || { grep -a "\[calibrate\]" "$log" >&2; echo "[run-twin] 맞추지 못했다 (기록: $log)" >&2; exit 1; }
  fi
fi
scene=approach demo_args=()
if [ -n "$demo" ]; then demo_args=(--motion "$demo"); case "$demo" in arm|base|curve) scene=curve ;; pick) scene=pick ;; esac; fi
"$bin/physical_ai_truth" --seed "$seed" --answers "$truth/answers/live_$seed" --live --scene "$scene" "${demo_args[@]}" --config "$truth/configs/app.yaml" --place left &
real=$!
"$bin/physical_ai_twin" --found "$found" --scene "$scene" --config "$twin/configs/app.yaml" --place right &
copy=$!
trap 'kill $real $copy 2> /dev/null || true; wait' EXIT  # TERM: 뒤에서 도는 것은 bash 가 INT 를 막아 둔다
wait -n $real $copy || true
