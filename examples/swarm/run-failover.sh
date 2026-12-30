#!/usr/bin/env bash
# 창 없이 자동으로 (3 분쯤): 두 조에 그림을 시키고, 조장 1 을 죽였다가 되살리고, 먹통으로 만들었다가 풀고, 참값으로 잰 표를 낸다.   ./run-failover.sh [--film FILE.mp4] [--radio]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/build.sh" all
exec python3 "$here/tools/failover.py" "$@"
