#!/usr/bin/env bash
# 제어기를 도는 중에 바꿔 끼우며 같은 목표들을 보낸다: MoveIt → 배운 정책 fast → gentle → 다시 MoveIt (창 없이)
#   ./run-swap.sh [swap 의 인자: --targets 20 --seconds 6 --policies DIR,DIR …]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0; fi
"$here/build.sh" swap
policies="$here/artifacts/ml/rl_reach"
exec "$here/build/swap" --config "$here/configs/app.yaml" --policies "$policies/fast,$policies/gentle" "$@"
