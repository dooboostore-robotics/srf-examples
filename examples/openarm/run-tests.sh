#!/usr/bin/env bash
# 시험: 충돌 검사 (진짜 로봇의 모양으로, 팔은 필요 없다), 화면의 팔 명령과 IK. 로봇의 몸을 읽으므로 ROS 2 를 source 한 셸에서
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" tests
"$here/make-config.sh" "$here/artifacts/tests.yaml"
OPENARM_CONFIG="$here/artifacts/tests.yaml" "$here/build/openarm_tests"
node "$here/tests/test_ik.mjs"
