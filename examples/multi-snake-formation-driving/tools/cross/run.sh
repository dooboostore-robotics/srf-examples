#!/usr/bin/env bash
# The program of this robot (deploy.sh put it here). It connects to the control room and stands until it is told to drive. Ctrl+C stops it
#   CONTROL_ROOM=<address>:9100 ./run.sh
set -euo pipefail
cd "$(dirname "$0")"
opencr=/dev/opencr
[ -e "$opencr" ] || opencr=/dev/ttyACM0  # a robot without the udev rule
exec ./bin/snake_formation_robot --config configs/app.yaml --artifacts artifacts --opencr "$opencr" --server "${CONTROL_ROOM:-@CONTROL_ROOM@}" "$@"
