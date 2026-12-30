#!/usr/bin/env bash
# tests/ 의 테스트 프로젝트를 빌드하고 돌린다.   ./run.sh          전부      ./run.sh robot   이름에 robot 이 든 것만
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cmake -S "$here" -B "$here/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build "$here/build" -j"$(sysctl -n hw.ncpu 2>/dev/null || nproc)"
ctest --test-dir "$here/build" --output-on-failure ${1:+-R "$1"}
