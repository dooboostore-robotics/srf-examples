#!/usr/bin/env bash
# 관절 몇 개를 옮긴다 (rad, 손가락은 m). robot 이나 simulator 가 떠 있을 때. Ctrl-C 는 팔을 세운다. SERVER=127.0.0.1:9000
#   ./run-move.sh --controller left_joint_trajectory_controller --time 3 openarm_left_joint4=1.0 openarm_left_joint6=0.2
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" move
exec "$here/build/move" --config "$here/configs/app.yaml" --server "${SERVER:-127.0.0.1:9000}" "$@"
