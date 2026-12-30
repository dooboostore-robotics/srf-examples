#!/usr/bin/env bash
# 시험을 빌드하고 돌린다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" tests
exec "$here/build/manipulator_tests"
