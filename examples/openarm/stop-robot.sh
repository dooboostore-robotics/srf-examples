#!/usr/bin/env bash
# 진짜 팔의 app 을 정지한다 (run-robot.sh 로 띄운 것). 힘이 풀려 팔이 떨어진다: 받치고 부른다
set -euo pipefail
pattern='[/]openarm/build/robot( |$)'
name="$(basename "$0" .sh)"
pids=$(pgrep -f "$pattern" || true)
[ -z "$pids" ] && { echo "[$name] 실행 중 아님"; exit 0; }
# shellcheck disable=SC2086
kill -INT $pids
for _ in $(seq 1 50); do pgrep -f "$pattern" >/dev/null || { echo "[$name] 정지"; exit 0; }; sleep 0.1; done
echo "[$name] 아직 돌고 있다. 강제로 끄면 모터가 마지막 목표를 쥔 채 남는다: 팔의 전원을 끈다" >&2
exit 1
