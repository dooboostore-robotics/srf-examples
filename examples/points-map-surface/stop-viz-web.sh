#!/usr/bin/env bash
# 웹 Viz 를 정지한다 (run-viz-web.sh · run-simulator-vizweb.sh).
set -euo pipefail
pattern='[/]points_map_surface_viz_web'
name="$(basename "$0" .sh)"
pids=$(pgrep -f "$pattern" || true)
[ -z "$pids" ] && { echo "[$name] 실행 중 아님"; exit 0; }
# shellcheck disable=SC2086
kill -INT $pids
for _ in $(seq 1 50); do pgrep -f "$pattern" >/dev/null || { echo "[$name] 정지"; exit 0; }; sleep 0.1; done
pkill -KILL -f "$pattern" || true
echo "[$name] 정지 (강제)"
