#!/usr/bin/env bash
# recycling-ws 의 로봇 펌웨어 (srf_recycling_ws_real, 크로스컴파일 결과) 를 로봇의 ~/multi-control-ws/ 로 올린다. 소스 · git 없이.
#   ./deploy-pi.sh pak            (여러 대: ./deploy-pi.sh pak robot2)
#   먼저 ../recycling-ws/tools/cross/build-pi.sh  (펌웨어는 recycling-ws 와 같다 — 여기서 따로 빌드하지 않는다)
#   ~/multi-control-ws/  build/srf_recycling_ws_real · bin/srf · configs/ (공통 설정) · artifacts/<로봇>/configs/ (app.yaml · 로봇 설정) · engine/description · firmware/ (OpenCR 스케치, firmware/<로봇 이름>/) · lib/ · run.sh
#   run.sh 가 앱 이름을 그 로봇의 호스트명 ($HOSTNAME) 으로 한다 → viz 의 '로봇 찾기' 에 그 이름으로 나온다
#   켜기: ssh <로봇> 'cd ~/multi-control-ws && ./run.sh'   (실행 중인 엔진은 건드리지 않는다 — 바이너리는 새 이름으로 올리고 mv, 다시 켜야 반영)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
rw="$(cd "$here/../recycling-ws" && pwd)"
bin="$rw/build-aarch64"
[ -f "$bin/srf_recycling_ws_real.stripped" ] || { echo "먼저 $rw/tools/cross/build-pi.sh" >&2; exit 1; }
[ "$#" -ge 1 ] || { echo "usage: ./deploy-pi.sh <로봇 호스트> [...]" >&2; exit 2; }
run="$(mktemp)"; trap 'rm -f "$run"' EXIT
cat > "$run" <<'EOF'
#!/usr/bin/env bash
# 로봇 엔진 실행 (deploy-pi.sh 가 놓은 것). 인자는 그대로 넘긴다 (--help 참고)
cd "$(dirname "$0")"
export HOSTNAME  # bash 변수를 환경변수로 — 앱 이름 = 로봇 이름 = $HOSTNAME
export SRF_ROBOT_NAME="${SRF_ROBOT_NAME:-$HOSTNAME}"  # recycling-ws 엔진은 이 변수를 읽는다
export SRF_VIZ_SERVER="${SRF_VIZ_SERVER:-@VIZ_SERVER@}"  # PC 의 viz-web (./run-viz-web.sh, 피어 포트 9100). 꺼졌다 켜져도 1초마다 다시 붙는다
export LD_LIBRARY_PATH="$PWD/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"  # librealsense2 (시스템에 없는 로봇도 뜬다)
export SRF_RECYCLING_WS_SLAM_SENSORS="${SRF_RECYCLING_WS_SLAM_SENSORS:-lidar+camera}"  # multi-control: 라이다 (scan · 충돌 감시) + 카메라. 엔진 기본은 camera (라이다 안 씀)
[ -e /dev/opencr ] || export OPENCR_PORT="${OPENCR_PORT:-/dev/ttyACM0}"  # udev 규칙 (/dev/opencr) 이 없는 로봇
export SRF_RECYCLING_WS_ARTIFACTS_DIR="$PWD/artifacts"  # App 파일 뿌리 — 엔진은 artifacts/<App 이름 = 로봇 이름>/ (maps · configs · schedule) 를 쓴다
if [ -d artifacts/maps ] && [ ! -e "artifacts/$SRF_ROBOT_NAME/maps" ]; then mkdir -p "artifacts/$SRF_ROBOT_NAME" && mv artifacts/maps "artifacts/$SRF_ROBOT_NAME/maps"; fi  # 예전 자리의 지도를 App 폴더로 (한 번)
app_yaml="artifacts/$SRF_ROBOT_NAME/configs/app.yaml"  # 이 로봇의 App 설정 (deploy-pi.sh 가 이 PC 의 artifacts/<로봇>/configs 에서 보낸다) — 엔진에 --config 로 넘긴다
[ -f "$app_yaml" ] && set -- --config "$PWD/$app_yaml" "$@"  # 설정 파일이 없는 로봇 (turtle11 …) 은 설정 없이
exec ./build/srf_recycling_ws_real --urdf "$PWD/engine/description/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf" "$@"
EOF
for host in "$@"; do
  dst='~/multi-control-ws'
  ssh "$host" "mkdir -p $dst/build $dst/bin $dst/lib $dst/artifacts $dst/engine $dst/configs"
  rsync -az --delete "$rw/engine/description" "$host:multi-control-ws/engine/"
  fw="${host#*@}"; fw="${fw%%.*}"; [ -d "$here/firmware/$fw" ] || fw=pak  # 로봇 이름 폴더 (없으면 pak)
  rsync -az --delete --exclude build "$here/firmware/$fw/" "$host:multi-control-ws/firmware/"
  name="${host#*@}"; name="${name%%.*}"  # App 이름 = 호스트 이름
  rsync -az --delete "$here/configs/" "$host:multi-control-ws/configs/"  # 공통 설정 — 로봇 realsense.yaml 의 extends: ../../../configs/realsense.yaml 이 같은 자리에서 풀린다
  [ -d "$here/artifacts/$name/configs" ] && ssh "$host" "mkdir -p $dst/artifacts/$name" && rsync -az "$here/artifacts/$name/configs/" "$host:multi-control-ws/artifacts/$name/configs/"  # 로봇 설정 원본은 이 PC  # OpenCR 펌웨어 소스 (이 ws 의 복사본) — 컴파일 · 업로드는 로봇 안에서 (firmware/README.md)
  rsync -azL "$HOME"/.cache/srf-cross/pi/lib/librealsense2.so.2.* "$host:multi-control-ws/lib/"  # 크로스컴파일에 쓴 것 (pak 에서 가져온 소스 빌드)
  rsync -az "$bin/srf_recycling_ws_real.stripped" "$host:multi-control-ws/build/.srf_recycling_ws_real.new"
  rsync -az "$bin/srf.stripped" "$host:multi-control-ws/bin/.srf.new"
  ssh "$host" "cd $dst && mv build/.srf_recycling_ws_real.new build/srf_recycling_ws_real && mv bin/.srf.new bin/srf"
  # 이 로봇이 본 PC 주소 (ssh 가 알려 준다). 바꾸려면 VIZ_SERVER=<ip>:9100 ./deploy-pi.sh …
  viz="${VIZ_SERVER:-$(ssh "$host" 'echo "${SSH_CONNECTION%% *}"'):9100}"
  sed "s|@VIZ_SERVER@|$viz|" "$run" > "$run.host"
  rsync -az "$run.host" "$host:multi-control-ws/run.sh"; rm -f "$run.host"
  ssh "$host" "chmod +x $dst/run.sh && cd $dst && LD_LIBRARY_PATH=\$PWD/lib ./build/srf_recycling_ws_real --help >/dev/null 2>&1 && echo '[deploy] $host:~/multi-control-ws 준비됨' && du -sh $dst"
done
