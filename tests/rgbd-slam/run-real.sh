#!/usr/bin/env bash
# 손에 든 실기 RealSense D435 하나로 SLAM + 웹 Viz → http://localhost:8090/   (끝내기: Ctrl-C)
#   카메라를 15–20° 숙여 바닥이 보이게 들고 화면의 [시작] 을 누른다 → 5 초 뒤 SLAM 과 기록 (artifacts/real/*.mcap) 이 시작된다. 켜고 3 초쯤 가만히, 끝에는 처음 본 곳을 다시 본다.
#   ./run-real.sh --phone           카메라에 묶은 아이폰 (USB, SensorStream 앱) 의 IMU 도 기록에 담는다
#   ./run-real.sh --color-encoding jpeg --jpeg-quality 90   색을 JPEG 로 낸다 (기록이 작아진다). 안 주면 rgb8 = 카메라가 준 그대로
#   ./run-real.sh --replay F.mcap   카메라 대신 기록한 걸음을 다시 돌린다
#   ./run-real.sh --variant b      견줌용 설정 B (ICP 의 photometric · level_to_planes 를 켠다, configs/real_b.yaml). 안 주면 A. 녹화 이름이 <시각>-A · -B · -G.mcap 이 된다
#   ./run-real.sh --variant g --phone   B + 묶은 아이폰의 자이로 (configs/real_gyro.yaml). 시작하고 좌우 · 위아래 · 옆으로 흔들면 폰의 각도를 찾아 쓰기 시작한다. 그 전 · 못 찾은 때 · 폰이 끊긴 동안은 B 와 같다
#   빌드하지 않는다. 그냥 켜면 가장 새 고정판 (artifacts/pinned/<이름>, 그 폴더의 바이너리 · 설정만 쓴다), PIN=1222 면 그 고정판.
#   BUILD=<빌드 폴더> 면 그 바이너리 + 작업 트리의 설정 (빌드: ./build.sh real && ./build.sh viz-web → BUILD=../build)
#   PORT=9000 WEB_PORT=8090 MAPS=<폴더> (MAPS 는 BUILD 일 때만)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
if [ -z "${BUILD:-}" ]; then
  pin="${PIN:-$(cd "$here/artifacts/pinned" 2> /dev/null && ls -d */ 2> /dev/null | tr -d / | grep -v '\.part$' | LC_ALL=C sort | tail -1)}" || true  # 이름순 (LC_ALL=C: 1223 < 1223-tf, 말 설정과 상관없이)
  run="$here/artifacts/pinned/$pin/run.sh"
  [ -n "$pin" ] && [ -x "$run" ] || { echo "[run-real] 고정판이 없다 ($run). BUILD=<빌드 폴더> 를 준다" >&2; exit 1; }
  # 모르는 인자는 앱이 그냥 넘긴다: A · B 를 모르는 고정판 (1222) 이 말없이 A 로 돌지 않게
  if [[ " $* " == *" --variant "* ]] && ! grep -q -- "--variant)" "$run"; then echo "[run-real] 고정판 $pin 에는 --variant 가 없다" >&2; exit 2; fi
  exec "$run" "$@"
fi
args=()
variant=a
while [ $# -gt 0 ]; do
  if [ "$1" = --variant ]; then variant="${2:-}"; shift $(( $# > 1 ? 1 : 0 )); else args+=("$1"); fi
  shift
done
case "$variant" in
  a | A) config=real.yaml label=A ;;
  b | B) config=real_b.yaml label=B ;;
  g | G) config=real_gyro.yaml label=G ;;
  *) echo "[run-real] --variant 는 a · b · g (받은 것: '$variant')" >&2; exit 2 ;;
esac
build="$(cd "$BUILD" && pwd)"
port="${PORT:-9000}"
web_port="${WEB_PORT:-8090}"
"$build/rgbd-slam/rgbd_slam_viz_web" --handheld --server "127.0.0.1:$port" --port "$web_port" --bind 127.0.0.1 --config "$here/configs/real.yaml" > /tmp/rgbd_slam_viz_web_real.log 2>&1 &
viz_pid=$!
trap 'kill "$viz_pid" 2> /dev/null || true' EXIT
echo "[run-real] http://localhost:$web_port/"
"$build/rgbd-slam/rgbd_slam_real" --config "$here/configs/$config" --label "$label" --port "$port" --maps "${MAPS:-$here/artifacts/maps}" ${args[@]+"${args[@]}"}
