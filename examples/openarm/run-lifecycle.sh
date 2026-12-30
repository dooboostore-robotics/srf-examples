#!/usr/bin/env bash
# 노드의 상태를 보고 바꾼다 (ros2 lifecycle 처럼). robot 이나 simulator 가 떠 있을 때. SERVER=127.0.0.1:9000
#   ./run-lifecycle.sh get openarm
#   ./run-lifecycle.sh set openarm activate      두 팔에 힘을 준다, 지금 자세로
#   ./run-lifecycle.sh set openarm deactivate    힘을 푼다: 두 팔이 떨어진다
#   ./run-lifecycle.sh set iphone_imu_arm_teleop activate     아이폰 두 대로 두 팔을 움직인다 (끄기: deactivate). configs/teleop.yaml
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" lifecycle
exec "$here/build/lifecycle" --config "$here/configs/app.yaml" --server "${SERVER:-127.0.0.1:9000}" "$@"
