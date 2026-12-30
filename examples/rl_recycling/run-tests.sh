#!/usr/bin/env bash
# 시험. 이름으로 고른다:  SRF_TEST_FILTER=policy ./run-tests.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" tests
CUDA_VISIBLE_DEVICES='' exec "$here/build/rl_recycling_tests"
