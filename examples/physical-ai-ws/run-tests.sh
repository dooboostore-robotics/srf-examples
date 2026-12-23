#!/usr/bin/env bash
# 시험 (물리 시뮬 포함, 창 없이).  SRF_TEST_FILTER=arm ./run-tests.sh 로 고른다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" tests
exec "$here/build/physical_ai_tests"
