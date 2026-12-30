#!/usr/bin/env bash
# 시뮬레이터를 정지한다 (run-simulator.sh · run-simulator-vizweb.sh 로 띄운 것, 같이 뜬 웹 Viz 도).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/stop-viz-web.sh" >/dev/null 2>&1 || true
pattern='[/]points_map_surface_simulator'
name="$(basename "$0" .sh)"
pids=$(pgrep -f "$pattern" || true)
[ -z "$pids" ] && { echo "[$name] 실행 중 아님"; exit 0; }
# shellcheck disable=SC2086
kill -INT $pids
for _ in $(seq 1 50); do pgrep -f "$pattern" >/dev/null || { echo "[$name] 정지"; exit 0; }; sleep 0.1; done
pkill -KILL -f "$pattern" || true
echo "[$name] 정지 (강제)"
