#!/usr/bin/env bash
# 시험 한 벌을 띄우고 끝나면 내린다: YOLO 서버 · 앱 · object-detector · rl_recycling_trial. 창은 안 띄운다.
#   ./trial.sh rl|base PORT OUT_DIR [rl_recycling_trial 인자…]
#     rl = 이 폴더의 앱. 정책을 끄고 켜기는 trial 인자로 (--pick on|off) · base = 원본 examples/recycling-ws 의 지어 둔 것 (견줄 때만 읽는다)
#   BUILD = tests 빌드 폴더 · BASE_BUILD = 원본의 빌드 폴더 (base 만)
#   DETECT_SERVER = 검출 서버 실행 스크립트 (--host · --port) · DETECT_MODEL = 모델 이름 (복사한 ml/model.json 에 적는다)
#   PORT 는 앱, PORT+1 은 YOLO 서버, PORT+2 는 object-detector (base 만). 지도 · 일정은 OUT_DIR 의 복사본에 쓴다
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
here="$(cd "$(dirname "$0")" && pwd)"
base_ws="$here/../../examples/recycling-ws"
build="${BUILD:-$here/../build}/rl_recycling"
which="$1" port="$2"
mkdir -p "$3"
out="$(cd "$3" && pwd)"
shift 3
ws="$here" name=rl_recycling app="$build/rl_recycling" detector="$build/rl_recycling_object_detector"
if [ "$which" = base ]; then
  ws="$base_ws" name=srf_recycling_ws app="${BASE_BUILD:-$base_ws/build}/srf_recycling_ws_simulator" detector="${BASE_BUILD:-$base_ws/build}/srf_recycling_ws_object_detector"
fi
direct=() also=()
[ "$which" = base ] && direct=(--port $((port + 2))) also=(--detector "127.0.0.1:$((port + 2))")  # 원본 앱은 중계하지 않는다
rm -rf "$out/artifacts"
mkdir -p "$out/artifacts"
cp -r "$ws/artifacts/$name" "$out/artifacts/"
configs="$out/artifacts/$name/configs"
model="${DETECT_MODEL:-obb_40k}"
sed -i "s|\"detector\":{\"model\":\"[^\"]*\"}|\"detector\":{\"model\":\"$model\"}|" "$configs/ml/model.json"
grep -qF "\"model\":\"$model\"" "$configs/ml/model.json"

# 엔진이 환경 변수로만 받는 것
export RL_RECYCLING_SLAM_SENSORS="${RL_RECYCLING_SLAM_SENSORS:-lidar+camera}"
export RL_RECYCLING_SOFT_ITEMS="${RL_RECYCLING_SOFT_ITEMS:-0}"  # 0 = 딱딱한 물건
export RL_RECYCLING_ARTIFACTS_DIR="$out/artifacts" RL_RECYCLING_CONFIG_DIR="$configs" QT_QPA_PLATFORM=offscreen
unset RL_RECYCLING_MAPS_DIR SRF_RECYCLING_WS_MAPS_DIR
# 원본은 옛 이름으로 읽는다
export SRF_RECYCLING_WS_SLAM_SENSORS="$RL_RECYCLING_SLAM_SENSORS" SRF_RECYCLING_WS_SOFT_ITEMS="$RL_RECYCLING_SOFT_ITEMS"
export SRF_RECYCLING_WS_ARTIFACTS_DIR="$out/artifacts" SRF_RECYCLING_WS_CONFIG_DIR="$configs"
pids=()
stop() { ((${#pids[@]})) && kill "${pids[@]}" 2>/dev/null; wait; }
trap stop EXIT INT TERM

if [ -n "${DETECT_SERVER:-}" ]; then
  "$DETECT_SERVER" --host 127.0.0.1 --port $((port + 1)) >"$out/detect.log" 2>&1 &
else  # shortcut: 우리 서버 (object-detector-server) 가 모델을 갖출 때까지 원본의 것을 읽어 쓴다
  "$base_ws/tools/.venv/bin/python" "$base_ws/tools/detect_server.py" --host 127.0.0.1 --port $((port + 1)) >"$out/detect.log" 2>&1 &
fi
pids+=($!)
for _ in $(seq 60); do curl -fsS --max-time 2 "http://127.0.0.1:$((port + 1))/health" >/dev/null 2>&1 && break; sleep 1; done
if [ "$which" = base ]; then
  "$app" --headless --port "$port" --items 0 --obstacles 0 --config "$ws/configs/app.yaml" >"$out/app.log" 2>&1 &
else
  "$app" --port "$port" --items 0 --obstacles 0 --artifacts "$out/artifacts" --relay ${APP_ARGS:-} >"$out/app.log" 2>&1 &
fi
pids+=($!)
sleep 8
"$detector" --server "127.0.0.1:$port" "${direct[@]}" --sim --headless --detect-url "http://127.0.0.1:$((port + 1))/detect/$model" --config "$ws/configs/app.yaml" >"$out/detector.log" 2>&1 &
pids+=($!)
sleep 8
"$build/rl_recycling_trial" --server "127.0.0.1:$port" "${also[@]}" --out "$out/result.csv" "$@" | tee "$out/trial.log"
