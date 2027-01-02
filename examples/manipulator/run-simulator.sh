#!/usr/bin/env bash
# 시뮬레이터 app: 작업대 위의 팔. 오른쪽 탭에서 팔을 손으로 움직이고 손목 카메라를 본다
#   ./run-simulator.sh                                물건 넷 (configs/simulator/worlds/obstacles.yaml). WORLD=파일 로 다른 월드 (bench · random)
#   WORLD=configs/simulator/worlds/random.yaml ./run-simulator.sh --seed 3
#   ./run-simulator.sh --physics artifacts/twin/1/found.yaml     twin 이 잰 팔로
#   ./run-simulator.sh [--headless] [--no-camera] [--no-noise]     PORT=9000
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
exec "$here/build/simulator" --config "$here/configs/app.yaml" --artifacts "$here/artifacts/simulator" --world "${WORLD:-$here/configs/simulator/worlds/obstacles.yaml}" --port "${PORT:-9000}" "$@"
