#!/usr/bin/env bash
# 계획기 견주기: seed 마다 물건이 다른 작업대에서 네 계획기에 같은 길을 보내고 합계를 낸다 (창 없이)
#   ./run-compare.sh [첫 seed-끝 seed]      기본 0-7     JOBS=4 한꺼번에 도는 시뮬레이터 수 (8 개에 10 분쯤)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0; fi
"$here/build.sh" compare
seeds="${1:-0-7}"
out="$here/artifacts/compare"
mkdir -p "$out"
for seed in $(seq "${seeds%-*}" "${seeds#*-}"); do echo "$seed"; done |
  xargs -P "${JOBS:-4}" -I{} sh -c '"$1/build/compare" --config "$1/configs/app.yaml" --world "$1/configs/simulator/worlds/random.yaml" --seeds "$3" > "$2/$3.txt" 2>&1 || echo "seed $3: 실패 ($2/$3.txt)" >&2' _ "$here" "$out" {}
for seed in $(seq "${seeds%-*}" "${seeds#*-}"); do cat "$out/$seed.txt"; done | awk '
  $1 == "total" { for (i = 3; i < NF; i += 2) sum[$2, $i] += $(i + 1); if (!($2 in seen)) { seen[$2] = 1; order[++n] = $2 } }
  END {
    printf "%-15s %5s %8s %8s %7s %8s %9s %9s\n", "planner", "ways", "arrived", "refused", "missed", "touched", "plan ms", "motion s"
    for (i = 1; i <= n; ++i) { p = order[i]; w = sum[p, "ways"]; a = sum[p, "arrived"]
      printf "%-15s %5d %8d %8d %7d %8d %9.0f %9.1f\n", p, w, a, sum[p, "refused"], sum[p, "missed"], sum[p, "touched"], w ? sum[p, "plan_ms_sum"] / w : 0, a ? sum[p, "motion_s_sum"] / a : 0 } }'
