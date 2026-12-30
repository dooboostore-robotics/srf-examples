#!/usr/bin/env bash
# 실물 녹화 하나를 색 영상만의 odometry 로 돌리고 (깊이는 숨긴다), 같은 녹화의 깊이 ICP 와 견준다.
#   ./tools/visual-real.sh artifacts/real/F.mcap
#   HEIGHT=1.3            걷기 시작할 때 바닥에서 카메라까지 줄자로 잰 높이 (m). 주면 rgb 를 미터로도 돌린다
#   IMU_XYZ=0,0,0.08      base_link (카메라 손잡이) 에서 폰까지 (m, 앞 · 왼쪽 · 위). 3 cm 안이면 된다
#   GRAVITY_REMOVED=true  폰의 앱이 중력을 뺀 가속도를 낸다 (가만히 둔 폰의 가속도가 0 쯤). 기본은 false — 노드가 "가속도에 중력이 없다" 고 하면 켠다
#   CALIBRATE=true        폰의 시각 차이 · 묶인 각도를 이 녹화로 다듬고 돌린다 (tools/visual_calibrate.py, 90 초치를 27 번 — 몇 분). 5 ms · 1° 가 결과를 정한다: 켜는 것을 권한다
#   IMU_RPY=r,p,y IMU_LATE=0.010   폰의 각도 (rad) · 늦은 시각 (s). 안 주면 녹화의 handheld/phone_align (걷기 전에 흔들어 찾은 값)
# ICP 도 참값이 아니다: 숫자는 오차가 아니라 둘의 차이다. 되돌아온 자리 · 줄자로 잰 벽으로 따로 확인한다.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
bag="${1:?녹화 파일 (.mcap)}"
replay="${BUILD:-$here/build}/rgbd_slam_visual_replay"
out="${OUT:-$here/artifacts/visual/$(basename "$bag" .mcap)}"
mkdir -p "$out"
printf 'imu_gravity_removed: %s\n' "${GRAVITY_REMOVED:-false}" > "$out/rgb-imu.yaml"
printf 'camera_height: %s\n' "${HEIGHT:-0}" > "$out/rgb-height.yaml"
run() { "$replay" --bag "$bag" --odometry "$2" --out "$out/$1.csv" --stats "$out/$1.stats" "${@:3}" > "$out/$1.log" 2>&1 || { echo "[FAIL] $1 (로그: $out/$1.log)"; return 0; }; }
if [ "${CALIBRATE:-false}" = true ]; then
  # 걷기 전에 찾은 값에서 시작한다
  found="$("$replay" --bag "$bag" --odometry rgb-imu --out "$out/start.csv" --seconds 0.1 2>&1 | grep -o 'late=.*' || true)"
  rpy="${IMU_RPY:-$(sed -n 's/.*rpy=//p' <<< "$found")}"; late="${IMU_LATE:-$(sed -n 's/late=\([^ ]*\).*/\1/p' <<< "$found")}"
  [ -n "$rpy" ] || { echo "폰의 각도를 모른다: 녹화에 handheld/phone_align 이 없다 — IMU_RPY 를 준다" >&2; exit 1; }
  echo "── 폰의 시각 · 각도 다듬기 (처음: late=${late:-0} rpy=$rpy)"
  "$here/tools/visual_calibrate.py" "$replay" "$bag" --rpy="$rpy" --late="${late:-0}" --xyz="${IMU_XYZ:-0,0,0}" $([ "${GRAVITY_REMOVED:-false}" = true ] && echo --gravity-removed) | tee "$out/calibrate.log"
  IMU_RPY="$(sed -n 's/^BEST.* rpy=\([^ ]*\).*/\1/p' "$out/calibrate.log")"; IMU_LATE="$(sed -n 's/^BEST late=\([^ ]*\).*/\1/p' "$out/calibrate.log")"
fi
[ -z "${IMU_LATE:-}" ] || printf 'imu_time_offset: %s\n' "$IMU_LATE" >> "$out/rgb-imu.yaml"
run icp icp --params-file "$here/configs/icp_odometry_real.yaml" &
run rgb rgb &
run rgb-imu rgb-imu --params-file "$out/rgb-imu.yaml" --imu-xyz "${IMU_XYZ:-0,0,0}" ${IMU_RPY:+"--imu-rpy=$IMU_RPY"} &
[ -z "${HEIGHT:-}" ] || run rgb-height rgb --params-file "$out/rgb-height.yaml" &
wait
for name in rgb rgb-height rgb-imu; do
  [ -f "$out/$name.log" ] || continue
  echo "── $name"
  grep -hE "RESULT|phone_align|중력|크기를 찾았다|잃어버렸다|새로 시작" "$out/$name.log" || true
  "$here/tools/visual_score.py" "$out/$name.csv" "$out/icp.csv" --label "$name (icp 와의 차이)" || true
done
echo "CSV · 로그: $out"
