#!/usr/bin/env bash
# build-pi.sh 로 만든 바이너리와 실행에 필요한 것만 Pi 에 놓는다 (소스 · git 없이).
#   PI_HOST:PI_ROOT/examples/recycling-ws/
#     build/srf_recycling_ws_real   로봇 엔진 (strip)        bin: srf (bag · topic 명령)
#     engine/description/           URDF (+ meshes)
#     artifacts/models/             Pi 에 있던 것 — PC 의 models 는 학습용 GB 단위라 보내지 않는다
#     artifacts/<App>/              로봇 App 의 파일 (App 이름 = SRF_ROBOT_NAME, 없으면 srf_recycling_ws — 엔진이 artifacts/<App 이름>/ 을 쓴다)
#       maps/                       지도 — 로봇에서 만든 지도가 있으니 이미 있는 파일은 덮지 않는다
#       configs/policy/             미션 정책 — Pi 에서 고친 것 (더 새 파일) 은 덮지 않는다 (rsync -u)
#       configs/ml/model.json       쓸 AI 모델 (detector · vla) — viz 에서 고르면 로봇이 고친다. 위와 같이 rsync -u
#       configs/detector/ · offset/ 그리퍼 무시 마스크 · real_realsense_ignore.json · offset/real_vla_gripper_offset.json — 위와 같이 rsync -u
#     예전 자리 (artifacts/maps · configs · schedule) 가 Pi 에 있으면 App 폴더로 한 번 옮긴다 (Pi 에서 고친 것을 잃지 않게)
#     run.sh                        실행 (검출기 주소 SRF_RECYCLING_WS_DETECT_URL, 기본 pa200)
#   실행 중인 엔진은 건드리지 않는다 — 바이너리는 새 이름으로 올리고 mv 로 바꾼다 (다시 켜야 반영)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
pi_host="${PI_HOST:-pak}"
pi_root="${PI_ROOT:-/home/pak/srf-robot}"
dst="$pi_root/examples/recycling-ws"
bin="$ws/build-aarch64"
[ -f "$bin/srf_recycling_ws_real.stripped" ] || { echo "먼저 ./tools/cross/build-pi.sh" >&2; exit 1; }
app="${SRF_ROBOT_NAME:-srf_recycling_ws}"  # Pi 엔진의 App 이름 = 파일 폴더 이름
src="$ws/artifacts/srf_recycling_ws"       # PC 의 로봇 App 폴더 (시뮬 로봇도 같은 이름)
ssh "$pi_host" "mkdir -p '$dst/build' '$dst/bin' '$dst/artifacts/models' '$dst/engine' '$dst/artifacts/$app' && cd '$dst/artifacts' && for d in maps configs schedule; do if [ -d \$d ] && [ ! -e '$app'/\$d ]; then mv \$d '$app'/\$d && echo \"[deploy] artifacts/\$d → artifacts/$app/\$d\"; fi; done; mkdir -p '$app/maps' '$app/configs' '$app/schedule'"
rsync -az --delete "$ws/engine/description" "$pi_host:$dst/engine/"
rsync -az --ignore-existing "$src/maps/" "$pi_host:$dst/artifacts/$app/maps/"
rsync -azu "$src/configs/" "$pi_host:$dst/artifacts/$app/configs/"  # policy · detector · offset · ml/model.json — Pi 에서 고친 것 (더 새 파일) 은 덮지 않는다
rsync -az "$bin/srf_recycling_ws_real.stripped" "$pi_host:$dst/build/.srf_recycling_ws_real.new"
rsync -az "$bin/srf.stripped" "$pi_host:$dst/bin/.srf.new"
ssh "$pi_host" "mv '$dst/build/.srf_recycling_ws_real.new' '$dst/build/srf_recycling_ws_real' && mv '$dst/bin/.srf.new' '$dst/bin/srf'"
cat > "$bin/run.sh" <<'EOF'
#!/usr/bin/env bash
# 로봇 엔진 실행 (deploy-pi.sh 가 놓은 것). 인자는 그대로 넘긴다 (--help 참고)
cd "$(dirname "$0")"
export SRF_RECYCLING_WS_DETECT_URL="${SRF_RECYCLING_WS_DETECT_URL:-http://pa200.local:8768/detect}"  # pa200 검출기 (GPU). 모델은 viz 분리수거 탭에서 고른다 (또는 …/detect/<모델> 로 준다 — 서버에 기본 모델이 없다) — pak 의 /etc/hosts 로 푼다 (documents/network.md)
export SRF_RECYCLING_WS_ARTIFACTS_DIR="${SRF_RECYCLING_WS_ARTIFACTS_DIR:-$PWD/artifacts}"  # App 파일 뿌리 — 엔진은 artifacts/<App 이름>/ 의 configs · maps · schedule 를 쓴다
exec ./build/srf_recycling_ws_real --config "$PWD/artifacts/${SRF_ROBOT_NAME:-srf_recycling_ws}/configs/app.yaml" "$@"  # App 설정 (이 PC 의 artifacts/srf_recycling_ws/configs 에서 보낸 것)
EOF
chmod +x "$bin/run.sh"
rsync -az "$bin/run.sh" "$pi_host:$dst/run.sh"
ssh "$pi_host" "cd '$dst' && ./build/srf_recycling_ws_real --help >/dev/null 2>&1 && echo '[deploy] $pi_host:$dst 준비됨' && du -sh '$dst'"
