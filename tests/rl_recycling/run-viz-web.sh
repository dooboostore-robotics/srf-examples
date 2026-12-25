#!/usr/bin/env bash
# rl_recycling 의 웹 Viz 를 빌드해 떠 있는 앱 (기본 127.0.0.1:9700) 에 붙인다 → http://localhost:8080/   (끝내기: Ctrl-C 또는 ./stop-viz-web.sh)
#   SERVER=호스트:포트 WEB_PORT=8080 JOBS=N (기본 nproc) ./run-viz-web.sh
#   BUILD=<tests 빌드 폴더>  그 폴더의 바이너리를 빌드하지 않고 쓴다
#   ./run-viz-web.sh --bind 0.0.0.0        다른 기기에서도 (터미널에 나온 주소와 PIN 6 자리). 안 주면 이 PC 에서만
#   ./run-viz-web.sh --key-file FILE --server-key KEY     로봇이 목록의 App 만 받을 때 (비밀키는 파일로만 준다)
# 검출 서버 패널은 object-detector 앱이 낸 것을 본다: 앱을 --relay 로 띄워야 여기까지 온다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
build="${BUILD:-$here/../build}"
if [ -z "${BUILD:-}" ]; then
  cmake -S "$here/.." -B "$build" -DCMAKE_BUILD_TYPE=Release > /dev/null
  cmake --build "$build" -j"${JOBS:-$(nproc)}" --target rl_recycling_viz_web
fi
echo "[run-viz-web] http://localhost:${WEB_PORT:-8080}/  (server ${SERVER:-127.0.0.1:9700})"
exec "$build/rl_recycling/viz/web/rl_recycling_viz_web" --server "${SERVER:-127.0.0.1:9700}" --port "${WEB_PORT:-8080}" --config "$here/configs/app.yaml" "$@"
