#!/usr/bin/env bash
# 드론 48 대가 있는 시뮬레이터.   ./run-simulator.sh [--headless] [--report FILE] [--film FILE.mp4]     WORLD=file DEVICES=file
#   --autopilots  드론의 프로그램은 밖에서: ./run-real.sh all --fly
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" simulator
exec "$here/build/swarm_simulator" --config "$here/configs/simulator.yaml" --world "${WORLD:-$here/configs/simulator/worlds/night.yaml}" --devices "${DEVICES:-$here/configs/simulator_devices.yaml}" --drone "$here/configs/drone.yaml" --squad1 "$here/secrets/squad1.yaml" --squad2 "$here/secrets/squad2.yaml" "$@"
