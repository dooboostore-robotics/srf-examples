#!/usr/bin/env bash
# Qt 화면. ./run-simulator.sh 나 ./run-robot.sh 에 붙는다. SERVER=127.0.0.1:9000. 그 밖의 인자는 srf-viz 가 읽는다 (--help)
#   로봇의 메시는 ROS 2 에 깔린 패키지에서 읽으므로 (make-config.sh) OpenArm 을 띄운 것과 같은 셸 (install/setup.bash 를 source 한) 에서 부른다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" viz-qt
config="$here/artifacts/viz_qt.yaml"
"$here/make-config.sh" "$config"
exec "$here/build/viz_qt" --config "$config" --server "${SERVER:-127.0.0.1:9000}" "$@"
