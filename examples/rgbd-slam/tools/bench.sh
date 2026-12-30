#!/usr/bin/env bash
# 재생 벤치: 담아 둔 기록 (record.sh 가 만든 artifacts/bench/recordings/*.mcap) × cartographer 변형 (configs/variants/*.yaml) 을 rgbd_slam_replay 로 돌려 표 · CSV 로 낸다.
#   ./tools/bench.sh configs/variants/*.yaml            기록 전부 × 변형 (동시에 JOBS 개, 기본 6)
#   RECORDINGS="a.mcap b.mcap" ./tools/bench.sh v.yaml   기록을 골라서     SECONDS_LIMIT=60 ./tools/bench.sh …  기록마다 앞 60 초만
#   ICP_PARAMS="configs/icp_variants/icp_default.yaml configs/icp_variants/icp_lego.yaml" ./tools/bench.sh configs/variants/baseline.yaml   ICP 변형까지 (기록 × 변형 × ICP, 이름 = 변형+ICP, 바퀴 몸은 ICP 를 안 쓴다)
#   BUILD=<빌드 폴더> (기본 build — ./build.sh replay 로 만든다)     OUT=<결과 폴더> (기본 artifacts/bench/results/<시각>)
#   표: 월드 · 몸 · 변형마다 지도 오차 (평균 · 최대 · 끝, m) · 처음 1 m 넘은 시각 · odom 밀림 % · odom z 최대 (m) · 최대 회전 속도 · 360° 회전 구간 yaw 오차 · 구름 Hz · 구름마다 ms.
#   재생은 결정적이다 (같은 기록 · 같은 yaml = 같은 오차) — 시간 칸 (ms · cpu) 만 매번 다르다. 돌리는 동안 GPU 사용률 · CPU 사용률을 재 끝에 적는다.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
build="${BUILD:-$here/build}"
replay="$build/rgbd_slam_replay"
[ -n "${BUILD:-}" ] || "$here/build.sh" replay > /dev/null
[ $# -gt 0 ] || { echo "usage: ./tools/bench.sh <variant.yaml>..." >&2; exit 2; }
recordings="${RECORDINGS:-$(ls "$here"/artifacts/bench/recordings/*.mcap 2> /dev/null || true)}"
[ -n "$recordings" ] || { echo "기록이 없다: ./tools/record.sh 로 먼저 담는다" >&2; exit 1; }
out="${OUT:-$here/artifacts/bench/results/$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out/logs"
csv="$out/bench.csv"
rm -f "$csv"

# 일거리: 기록 × 변형 한 줄씩
jobs_file="$out/jobs.txt"
: > "$jobs_file"
icps="${ICP_PARAMS:--}"  # - = --icp-params 없음 (노드 기본값)
for rec in $recordings; do
  for variant in "$@"; do
    for icp in $icps; do echo "$rec $variant $icp" >> "$jobs_file"; done
  done
done

# 쓰는 동안 GPU (nvidia-smi) · 전체 CPU (/proc/stat) 를 잰다
gpu_log="$out/gpu.csv"
( while true; do nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader,nounits 2> /dev/null | head -1 >> "$gpu_log" || true; sleep 2; done ) &
sampler=$!
trap 'kill $sampler 2> /dev/null || true' EXIT
read -r _ u1 n1 s1 i1 w1 q1 sq1 _ < /proc/stat

run_one() {
  local rec="$1" variant="$2" icp="$3" label name icp_args=()
  label="$(basename "$variant" .yaml)"
  [ "$icp" = "-" ] || { label="$label+$(basename "$icp" .yaml)"; icp_args=(--icp-params "$icp"); }
  name="$(basename "$rec" .mcap)__$label"
  "$replay" --bag "$rec" --params-file "$variant" "${icp_args[@]}" --label "$label" --trajectory "$out/logs/$name.traj.csv" \
    ${SECONDS_LIMIT:+--seconds "$SECONDS_LIMIT"} > "$out/logs/$name.log" 2>&1 || echo "[FAIL] $name (로그: $out/logs/$name.log)" >&2
  grep -h "^RESULT" "$out/logs/$name.log" || true
}
export -f run_one
export replay out SECONDS_LIMIT
xargs -P "${JOBS:-6}" -L 1 bash -c 'run_one "$0" "$1" "$2"' < "$jobs_file" > "$out/results.txt"

read -r _ u2 n2 s2 i2 w2 q2 sq2 _ < /proc/stat
kill $sampler 2> /dev/null || true
busy=$(( (u2 + n2 + s2 + q2 + sq2) - (u1 + n1 + s1 + q1 + sq1) )); idle=$(( (i2 + w2) - (i1 + w1) ))
cpu_total=$(awk -v b="$busy" -v i="$idle" 'BEGIN { t = b + i; printf "%.0f", (t > 0 ? 100 * b / t : 0) }')
gpu_stat=$(awk -F', ' '{ s += $1; if ($1 > m) m = $1; if ($2 > mm) mm = $2; n++ } END { if (n) printf "평균 %.0f %% · 최대 %d %% · 메모리 최대 %d MiB (표본 %d)", s / n, m, mm, n; else print "nvidia-smi 없음" }' "$gpu_log")

# RESULT 줄 → 표 · CSV (key=value 를 읽는다)
awk -v csv="$csv" '
  function val(k,   r) { r = ""; if (match($0, " " k "=[^ ]*")) { r = substr($0, RSTART + length(k) + 2, RLENGTH - length(k) - 2) } return r }
  BEGIN {
    cols = "world body label map_mean map_max map_final yaw_mean yaw_max diverge_t odom_drift_pct odom_z_max rot_max_dps spin_yaw_mean spin_yaw_max cloud_hz matched rejected loops ms_mean ms_p95 cpu bag"
    n = split(cols, c, " ")
    printf "%-9s %-14s %-24s %8s %8s %8s %8s %8s %8s %8s %7s %7s %8s %8s %8s %11s %5s %6s %7s %7s %6s\n", "world", "body", "variant", "mean_m", "max_m", "final_m", "yaw_mean", "yaw_max", "diverge", "odom%", "odom_z", "rot°/s", "spin_yaw", "spin_max", "cloudHz", "match/rej", "loops", "ms", "ms_p95", "cpu", "bag"
    line = ""; for (i = 1; i <= n; i++) line = line (i > 1 ? "," : "") c[i]; print line > csv
  }
  /^RESULT/ {
    printf "%-9s %-14s %-24s %8s %8s %8s %8s %8s %8s %8s %7s %7s %8s %8s %8s %11s %5s %6s %7s %7s %s\n", val("world"), val("body"), val("label"), val("map_mean"), val("map_max"), val("map_final"), val("yaw_mean"), val("yaw_max"), val("diverge_t"), val("odom_drift_pct"), val("odom_z_max"), val("rot_max_dps"), val("spin_yaw_mean"), val("spin_yaw_max"), val("cloud_hz"), val("matched") "/" val("rejected"), val("loops"), val("ms_mean"), val("ms_p95"), val("cpu"), val("bag")
    line = ""; for (i = 1; i <= n; i++) line = line (i > 1 ? "," : "") val(c[i]); print line > csv
  }' <(sort -t' ' -k3,3 -k5,5 -k2,2 "$out/results.txt")
echo
echo "diverge = 지도 오차가 처음 1 m 를 넘은 시각 (s, -1.0 = 안 넘었다) · spin_yaw = 제자리 360° 회전 구간 yaw 오차 평균/최대 (°) · rot°/s = 진실 최대 회전 속도"
# 장치: 로그의 TSDF 백엔드 · matcher 장치 줄 (재생 첫 로그)
first_log=$(ls "$out"/logs/*.log | head -1)
echo "장치: $(grep -ho 'TSDF [^·]*' "$first_log" | head -1) · $(grep -ho 'matcher: 따라가기.*' "$first_log" | head -1)"
echo "사용률 (돌리는 동안): CPU 전체 ${cpu_total} % ($(nproc) 코어) · GPU $gpu_stat"
echo "CSV: $csv · 로그: $out/logs"
