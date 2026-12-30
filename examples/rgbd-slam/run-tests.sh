#!/usr/bin/env bash
# 시험 (장치 없이, 1–2 분): 걷는 사람 · 폰 각도, 가짜 카메라와 가짜 폰으로 실기 앱의 흐름
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" tests
ctest --test-dir "$here/build" --output-on-failure
