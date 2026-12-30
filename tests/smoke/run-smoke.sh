#!/usr/bin/env bash
# 라이브러리를 고친 뒤: 앱마다 시뮬을 창 없이 띄워 가장 작은 진짜 일을 시키고 한 줄씩 적는다 (통과 · 실패 · 까닭 · 초). 하나라도 실패면 1 로 끝난다.
#   ./run-smoke.sh                  전부        ./run-smoke.sh recycling-ws rgbd-slam    고른 것만 (이름은 아래 all · extra)
#   BUILD=<빌드 폴더> (기본 ../build/smoke)     JOBS=N (기본 nproc)     NO_BUILD=1  지어 둔 것으로     CMAKE_ARGS="-D…"  cmake 에 더 넘길 것
#   PORT=9500  여기부터 셋을 쓴다                OUT=<폴더>  로그 · 지도 (기본: 임시 폴더, 다 통과하면 지운다)
#   BAG=<녹화.mcap>  rgbd-slam 이 되돌릴 녹화    LIBREALSENSE_ROOT=<설치 폴더>  rgbd_slam_real 을 지을 때
# 있는 지도 · 녹화에는 쓰지 않는다. rl_recycling 은 GPU 와 examples/recycling-ws 의 YOLO 를 쓴다 (trial.sh)
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
build="${BUILD:-$here/../build/smoke}"
port="${PORT:-9500}"
bag="${BAG:-$root/examples/rgbd-slam/artifacts/real/20261223-134922-G.mcap}"
keep="${OUT:-}"
out="${OUT:-$(mktemp -d)}"
mkdir -p "$build" "$out"
build="$(cd "$build" && pwd)" out="$(cd "$out" && pwd)"
client="$build/tests/smoke/smoke_client"
all=(recycling-ws multi-control-ws physical-ai-ws rl_recycling-lidar rl_recycling-lidar+camera rl_recycling-stop rgbd-slam)
extra=(default-ws)  # 지금 안 쓰는 앱: 이름을 적을 때만 돈다
export QT_QPA_PLATFORM=offscreen SRF_SIM_VIEW=cpu  # GPU 화면 (QOpenGLWidget) 은 offscreen 에서 죽는다
ulimit -c 0  # 죽은 앱의 코어로 디스크를 채우지 않는다
unset DISPLAY WAYLAND_DISPLAY SRF_VIZ_SERVER SRF_SERVER SRF_DEFAULT_WS_MAPS_DIR SRF_RECYCLING_WS_MAPS_DIR SRF_RECYCLING_WS_CONFIG_DIR

args=(-DCMAKE_BUILD_TYPE=Release)
command -v ccache > /dev/null && args+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
[ -z "${LIBREALSENSE_ROOT:-}" ] || args+=(-DREALSENSE_SRF_LIBREALSENSE_ROOT="$LIBREALSENSE_ROOT")
for src in "$root"/tests/build/_deps/*-src; do  # MuJoCo 들의 소스는 tests/build 가 받아 둔 것을 같이 쓴다
  [ -d "$src" ] && name="$(basename "$src" -src)" && args+=("-DFETCHCONTENT_SOURCE_DIR_${name^^}=$src")
done

compile() {  # 이름 소스 타깃… (LC_ALL=C: 오류 줄을 error 로 찾는다)
  # shellcheck disable=SC2086
  cmake -S "$2" -B "$build/$1" "${args[@]}" ${CMAKE_ARGS:-} && LC_ALL=C cmake --build "$build/$1" -j"${JOBS:-$(nproc)}" --target "${@:3}"
}
compile_app() {
  case "$1" in
    default-ws) compile default-ws "$root/examples/default-ws" srf_default_ws_simulator ;;
    multi-control-ws) compile multi-control-ws "$root/examples/multi-control-ws" multi_control_simulator ;;
    physical-ai-ws) compile physical-ai-ws "$root/examples/physical-ai-ws" physical_ai_truth physical_ai_twin ;;
    recycling-ws) compile recycling-ws "$root/examples/recycling-ws" srf_recycling_ws_simulator ;;
    rl_recycling-*) compile rl_recycling "$root/examples/rl_recycling" rl_recycling rl_recycling_object_detector rl_recycling_trial ;;
    rgbd-slam) compile rgbd-slam "$root/examples/rgbd-slam" rgbd_slam_real ;;
  esac
}

# 아래는 줄마다 자기 서브셸에서 돈다 (set -e): 적은 것이 까닭이 되고, 실패한 명령 하나면 그 줄은 실패다
pids=()
fail() { echo "$*"; exit 1; }
start() {  # 로그 포트 명령…: 띄우고 그 포트가 열릴 때까지. 이미 열려 있으면 남의 앱이다
  local log="$dir/$1.log" at="$2"
  shift 2
  [ -z "$(ss -ltnH "sport = :$at")" ] || fail "포트 $at 를 남이 쓴다 (PORT 를 바꾼다)"
  timeout -k 10 400 "$@" > "$log" 2>&1 &  # timeout: 이 스크립트가 죽어도 앱이 남지 않고, 신호가 trial.sh 의 자식까지 간다
  pids+=($!)
  for _ in $(seq 600); do
    [ -z "$(ss -ltnH "sport = :$at")" ] || return 0
    alive || return 1
    sleep 0.1
  done
  fail "60 초 안에 안 켜졌다 ($(basename "$log"))"
}
alive() { for pid in "${pids[@]}"; do kill -0 "$pid" 2> /dev/null || fail "앱이 죽었다: $(tail -qn 1 "$dir"/{app,truth,twin}.log 2> /dev/null | tail -n 1)"; done; }
wait_log() {  # 로그 글 초
  for _ in $(seq "$3"); do
    grep -aqE "$2" "$dir/$1.log" && return 0
    alive || return 1
    sleep 1
  done
  fail "$3 초 안에 안 나왔다: $2"
}
finish() {  # [또 받아 주는 끝값]: 일이 끝난 뒤에도 살아 있고, 끄면 곱게 끝나나
  alive
  local pid code
  for pid in "${pids[@]}"; do kill "$pid"; done
  for pid in "${pids[@]}"; do
    code=0; wait "$pid" || code=$?
    [ "$code" = 0 ] || [ "$code" = 143 ] || [ "$code" = "${1:-0}" ] || fail "끄다가 죽었다 (끝값 $code)"
  done
  pids=()
}
ask() { alive; timeout -k 5 200 "$client" "$@" 2>> "$dir/client.log" || { alive; return 1; }; }

# 멈춤: 하나가 안 서도 나머지를 다 잰다
stops() {  # 포트 일…: cancel 은 "cancel X Y", held 는 "held 토픽 꼴"
  local at="$1" bad=0 one
  shift
  for one in "$@"; do
    # shellcheck disable=SC2086
    set -- $one
    case "$1" in held) set -- "$1" --topic "$2" --how "$3" ;; *) set -- "$1" ${2:+--x "$2" --y "$3"} ;; esac
    ask "$@" --server "127.0.0.1:$at" --seconds 60 || bad=1
  done
  ! grep -aho -m 1 'the arm would collide.*' "$dir/app.log" || { echo "그래서 arm/stop 이 세운 것인지 모른다"; bad=1; }
  [ "$bad" = 0 ]
}

run_default-ws() {
  local bad=0
  start app "$port" env SRF_DEFAULT_WS_ARTIFACTS_DIR="$dir/artifacts" "$build/default-ws/srf_default_ws_simulator" --config "$root/examples/default-ws/configs/app.yaml" --port "$port" --slam --pucks 0
  ask drive --server "127.0.0.1:$port" --x 0.6 --y 0.0 --seconds 90 || bad=1
  ask plan --server "127.0.0.1:$port" --seconds 30 || bad=1
  finish
  [ "$bad" = 0 ]
}
run_multi-control-ws() {  # 실기처럼 로봇이 viz 서버 자리 (시험 프로그램) 로 붙어 온다
  local bad=0 maps="$dir/artifacts/smoke1/maps/smoke"
  start app "$port" env SRF_VIZ_SERVER="127.0.0.1:$((port + 1))" "$build/multi-control-ws/multi_control_simulator" --security off --robots smoke1:turtlebot --headless --port "$port" --artifacts "$dir/artifacts"
  ask drive --listen "$((port + 1))" --x 0.8 --y 0.0 --seconds 90 || bad=1
  ask save --listen "$((port + 1))" --seconds 60 || bad=1
  [ -s "$maps/map.yaml" ] && [ -s "$maps/map.pgm" ] || { echo "지도 파일이 없다"; bad=1; }
  stops "$port" "cancel 0 0" silence || bad=1
  finish
  [ "$bad" = 0 ]
}
run_physical-ai-ws() {  # 맞추기 (8 분) 대신 진짜의 물리값을 그대로 준다: 맞춘 쪽 (후) 이 안 맞춘 쪽 (전) 보다 진짜에 붙어야 한다
  start truth "$((port + 1))" "$build/physical-ai-ws/physical_ai_truth" --seed 101 --answers "$dir/answers" --live --scene curve --motion curve --headless --port "$((port + 1))" --config "$root/examples/physical-ai-ws/artifacts/truth/configs/app.yaml"
  start twin "$((port + 2))" "$build/physical-ai-ws/physical_ai_twin" --found "$dir/answers/physics.yaml" --server "127.0.0.1:$((port + 1))" --scene curve --headless --port "$((port + 2))" --config "$root/examples/physical-ai-ws/artifacts/twin/configs/app.yaml"
  sleep 40  # 진짜는 5 초 뒤부터 굽은 길을 20 초쯤 간다
  finish
  local last before after
  last="$(grep -a '| 후 ' "$dir/twin.log" | tail -n 1)" || fail "복제가 진짜에 붙지 못했다: $(tail -n 1 "$dir/twin.log")"
  read -r before after <<< "$(grep -oP '바퀴 \K[0-9.]+' <<< "$last" | paste -sd' ')"
  echo "바퀴 차이 ${before}° → ${after}°"
  awk -v b="$before" -v a="$after" 'BEGIN { exit !(a != "" && b + 0 > 5 && a + 0 < b / 4) }' || fail "같이 움직이지 않는다 (안 맞춘 쪽은 5° 넘게, 맞춘 쪽은 그 1/4 안이어야 한다)"
  start app "$((port + 1))" "$build/physical-ai-ws/physical_ai_truth" --seed 101 --answers "$dir/answers" --live --scene curve --headless --port "$((port + 1))" --config "$root/examples/physical-ai-ws/artifacts/truth/configs/app.yaml"
  stops "$((port + 1))" silence
  finish
}
run_recycling-ws() {  # 원본 폴더에는 아무것도 쓰지 않는다: 지도 · 일정은 복사본에, MUJOCO_LOG.TXT 는 $dir 에
  local bad=0 ws="$root/examples/recycling-ws"
  mkdir -p "$dir/artifacts"
  cp -r "$ws/artifacts/srf_recycling_ws" "$dir/artifacts/"
  start app "$port" env -C "$dir" SRF_RECYCLING_WS_ARTIFACTS_DIR="$dir/artifacts" "$build/recycling-ws/srf_recycling_ws_simulator" --headless --port "$port" --map recycling_facility --items 0 --obstacles 0 --config "$ws/configs/app.yaml"
  wait_log app 'localized=yes' 60  # 그 전에는 (0, 0) 에 있는 줄 알아 길이 없다고 한다
  ask drive --server "127.0.0.1:$port" --x 1.25 --y 0.55 --seconds 90 || bad=1  # 출발 (0.55, 0.55) 의 앞
  stops "$port" "cancel 0.55 0.55" silence arm_stop || bad=1  # 팔은 끝에: 카메라가 팔에 달려 있어 자리를 잃는다
  finish
  [ "$bad" = 0 ]
}
run_rl_recycling-lidar() { recycle lidar; }
run_rl_recycling-lidar+camera() { recycle lidar+camera; }
recycle() {
  mkdir -p "$dir/build/rl_recycling"
  ln -s "$build"/rl_recycling/* "$dir/build/rl_recycling/"
  rm "$dir/build/rl_recycling/rl_recycling"
  printf '#!/bin/bash\nexec %q %q "$@"\n' "$here/with-stacks.sh" "$build/rl_recycling/rl_recycling" > "$dir/build/rl_recycling/rl_recycling"
  chmod +x "$dir/build/rl_recycling/rl_recycling"
  start app "$port" env BUILD="$dir/build/rl_recycling" RL_RECYCLING_SLAM_SENSORS="$1" LC_ALL=C.UTF-8 bash "$root/examples/rl_recycling/tools/trial.sh" rl "$port" "$dir/trial" --mission --from 3000 --count 1
  ask moved --server "127.0.0.1:$port" --topic recycling/truth_pose --distance 0.5 --seconds 180
  finish 1  # trial.sh 는 도중에 끄면 1 로 끝난다: 그 자식이 죽었는지는 로그에서 본다
  ! grep -ahE -m 1 'terminate called|Aborted|Segmentation fault|received signal SIG(SEGV|ABRT)|안 꺼져서 스택을 남긴다' "$dir/app.log" "$dir"/trial/*.log || fail "끄다가 죽었다"
}
run_rl_recycling-stop() {  # 미션 없이 앱만: YOLO · GPU 를 안 쓴다
  local bad=0
  mkdir -p "$dir/artifacts"
  cp -r "$root/examples/rl_recycling/artifacts/rl_recycling" "$dir/artifacts/"
  start app "$port" env -C "$dir" RL_RECYCLING_SLAM_SENSORS=lidar RL_RECYCLING_ARTIFACTS_DIR="$dir/artifacts" RL_RECYCLING_CONFIG_DIR="$dir/artifacts/rl_recycling/configs" "$build/rl_recycling/rl_recycling" --port "$port" --items 0 --obstacles 0 --artifacts "$dir/artifacts"
  wait_log app 'localized=yes' 60
  stops "$port" "cancel 1.35 0.55" "e_stop 1.35 0.55" silence arm_stop arm_e_stop \
    "held cmd_vel_teleop slow" "held arm_joint_command slow" "held arm_joint_command nudge" "held arm_servo/joint_target nudge" || bad=1  # 고치기 전에 풀자 저절로 움직이던 넷
  finish
  [ "$bad" = 0 ]
}
run_rgbd-slam() {
  [ -f "$bag" ] || fail "녹화가 없다: $bag (BAG=)"
  start app "$port" "$build/rgbd-slam/rgbd_slam_real" --replay "$bag" --config "$root/examples/rgbd-slam/configs/real.yaml" --maps "$dir/maps" --records "$dir/records" --port "$port"
  wait_log app '다시 돌리기 끝' 240
  grep -aoE '넣은 장 [1-9][0-9]*' "$dir/app.log" || fail "녹화에서 구름이 하나도 안 나왔다"
  ask save --server "127.0.0.1:$port" --seconds 90
  [ -s "$dir/maps/smoke/map.yaml" ] && [ -s "$dir/maps/smoke/map.pgm" ] && [ -s "$dir/maps/smoke/surface.ply" ] || fail "지도 파일이 없다"
  finish
}

names=("$@")
[ $# -gt 0 ] || names=("${all[@]}")
for name in "${names[@]}"; do [[ " ${all[*]} ${extra[*]} " == *" $name "* ]] || { echo "모르는 이름: $name (${all[*]} ${extra[*]})" >&2; exit 2; }; done

row=""
trap '[ -z "$row" ] || { kill "$row"; wait "$row"; }; exit 130' INT TERM
failed=0
client_built=0
[ -n "${NO_BUILD:-}" ] || compile tests "$root/tests" smoke_client > "$out/build-client.log" 2>&1 || client_built=$?
for name in "${names[@]}"; do
  dir="$out/$name"
  rm -rf "$dir"
  mkdir -p "$dir"
  began=$SECONDS code=0
  if [ "$client_built" != 0 ]; then
    code=1; echo "시험 프로그램을 못 지었다 ($out/build-client.log)" > "$dir/why"
  elif [ -z "${NO_BUILD:-}" ] && ! compile_app "$name" > "$dir/build.log" 2>&1; then
    code=1; { echo "빌드 실패:"; grep -aE -m 1 'error: |undefined reference|CMake Error|\*\*\*' "$dir/build.log"; } > "$dir/why"
  fi
  built=$SECONDS
  if [ "$code" = 0 ]; then
    ( set -e; trap '[ ${#pids[@]} = 0 ] || kill "${pids[@]}" 2> /dev/null; wait' EXIT; trap 'exit 1' TERM; "run_$name" ) > "$dir/why" 2> "$dir/shell.log" &
    row=$!
    wait "$row" || code=$?
    row=""
  fi
  [ "$code" = 0 ] && word=통과 || { word=실패; failed=1; }
  printf '%s  %-26s %4d 초 (빌드 %d)  %s\n' "$word" "$name" $((SECONDS - built)) $((built - began)) "$(paste -sd'|' "$dir/why" | sed 's/|/ · /g')"
done
if [ "$failed" = 0 ] && [ -z "$keep" ]; then rm -rf "$out"; else echo "로그: $out"; fi
exit "$failed"
