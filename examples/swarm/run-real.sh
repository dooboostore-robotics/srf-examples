#!/usr/bin/env bash
# 드론 한 대의 프로그램 (드론에 실린 컴퓨터에서).   ./run-real.sh drone07 [--fly]     AUTOPILOT=14540 (PX4 가 말하는 UDP 포트)
#   --fly 가 없으면 시동을 걸지 않는다: 자리와 배터리만 알린다
# 드론 없이:  ./run-simulator.sh --autopilots 를 켜고  ./run-real.sh all --fly   → 같은 프로그램 48 개가 시뮬 비행 컨트롤러 (14540 ~ 14587) 를 몬다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
name="${1:?usage: ./run-real.sh drone01..drone48 | all [--fly]}"; shift
"$here/build.sh" real
one() { local i=$((10#${1#drone})); exec "$here/build/swarm_drone" --name "$1" --config "$here/secrets/squad$(((i - 1) / 24 + 1)).yaml" --drone "$here/configs/drone.yaml" --autopilot "$2" "${@:3}"; }
if [ "$name" != all ]; then one "$name" "${AUTOPILOT:-14540}" "$@"; fi
trap 'trap - EXIT; kill $(jobs -p) 2>/dev/null; wait' EXIT INT TERM
for i in $(seq 1 48); do one "$(printf 'drone%02d' "$i")" $((14539 + i)) "$@" & done
wait
