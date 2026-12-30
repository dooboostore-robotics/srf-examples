#!/usr/bin/env bash
# 조장 하나.   ./run-leader.sh 1   다른 터미널에서 ./run-leader.sh 2     Ctrl-C 로 끄면 그 조가 다른 조장에게 간다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
case "${1:-}" in 1) color=1,0.5,0.08 ;; 2) color=0.15,0.55,1 ;; *) echo "usage: ./run-leader.sh 1|2" >&2; exit 2 ;; esac
"$here/build.sh" leader
exec "$here/build/swarm_leader" --name "leader$1" --port "900$1" --config "$here/secrets/leader$1.yaml" --color "$color"
