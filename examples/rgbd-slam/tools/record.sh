#!/usr/bin/env bash
# 재생 벤치용 기록: 월드 × 몸마다 시뮬레이터를 SLAM 없이 (--record) 돌려 artifacts/bench/recordings/<월드>_<몸>_s<seed>.mcap 에 담는다 (한 번만 — 이미 있으면 건너뛴다).
#   ./tools/record.sh                                    기본 세트 (office · coworking · maze × handheld · turtlebot, seed 42, 300 초)
#   WORLDS="office" BODIES="handheld2 turtlebot2" DURATION=300 SEED=42 ./tools/record.sh
#   PORT=9500 (피어 포트 시작) · SPEED=1 (시뮬 배속 — 렌더가 밀리면 구름이 줄어든다, 기록은 시뮬레이션 시각이라 느려도 된다) · JOBS=2 (동시에)
#   한 기록은 손 몸 카메라 하나에 300 초 ≈ 3.2 GB (424×240 구름 30 Hz, zstd). 30 Hz 를 다 담으려면 SPEED=0.4 (렌더 한 쌍 40 ~ 60 ms).
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
build="${BUILD:-$here/build}"
[ -n "${BUILD:-}" ] || "$here/build.sh" simulator > /dev/null
dir="$here/artifacts/bench/recordings"
mkdir -p "$dir"
port="${PORT:-9500}"  # 피어 포트 (동시에 여럿 돌리면 겹치지 않게 PORT 를 달리 준다)
jobs=()
for world in ${WORLDS:-office coworking maze}; do
  for body in ${BODIES:-handheld turtlebot}; do
    name="${world}_${body}_s${SEED:-42}"
    if [ -f "$dir/$name.mcap" ]; then echo "있다: $name.mcap"; continue; fi
    port=$((port + 1))
    part="$dir/$name.$(date +%Y%m%d-%H%M%S).mcap.part"  # 녹화는 덮어쓰지 않는다: 끊긴 것이 있어도 새 이름
    "$build/rgbd_slam_simulator" --security off --headless --port "$port" --maps "$(mktemp -d)" --world "$world" --body "$body" --seed "${SEED:-42}" \
      --speed "${SPEED:-1}" --duration "${DURATION:-300}" --record "$part" > "$dir/$name.log" 2>&1 \
      && [ "$(stat -c %s "$part")" -gt 1000000 ] `# 1 MB 아래 = 구름이 없다 (예: maze 는 물리가 없어 3D 라이다가 쏠 형상이 없다)` \
      && mv -n "$part" "$dir/$name.mcap" && echo "담음: $name ($(grep -o '메시지.*' "$dir/$name.log"))" || echo "[FAIL] $name (로그: $dir/$name.log)" &
    jobs+=($!)
    if [ ${#jobs[@]} -ge "${JOBS:-2}" ]; then wait "${jobs[0]}"; jobs=("${jobs[@]:1}"); fi
  done
done
wait
