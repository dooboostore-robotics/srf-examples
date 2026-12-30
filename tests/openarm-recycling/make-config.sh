#!/usr/bin/env bash
# 이 컴퓨터의 설정 파일을 만든다: app.yaml + 로봇의 몸이 있는 자리 + 팔의 URDF
#   ./make-config.sh --urdf arm.urdf --package openarm_description=DIR --package openarm_bimanual_moveit_config=DIR [--package realsense2_description=DIR]
#   팔의 URDF 와 메시는 이 저장소에 없다: ROS 2 의 openarm_description 에서 온다. 만든 것은 artifacts/ 에 (git 에 안 들어간다)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
urdf="" packages=()
while [ $# -gt 0 ]; do
  case "$1" in
    --urdf) urdf="$2"; shift 2 ;;
    --package) packages+=("$2"); shift 2 ;;
    *) echo "usage: ./make-config.sh --urdf FILE --package NAME=DIR ..." >&2; exit 2 ;;
  esac
done
[ -f "$urdf" ] || { echo "[make-config] no such URDF: '$urdf'" >&2; exit 2; }
out="$here/artifacts/openarm_v1_description/urdf"
mkdir -p "$out"
cp "$urdf" "$out/openarm_v1.urdf"
{
  echo "extends: ../configs/app.yaml"
  echo "configs:"  # 경로는 이 파일 기준으로 읽힌다
  echo "  arms: ../../../examples/openarm/configs/arms.yaml"
  echo "  line: ../configs/line.yaml"
  echo "packages:"
  for package in "${packages[@]}"; do echo "  ${package%%=*}: \"${package#*=}\""; done
  echo "  openarm_v1_description: ./openarm_v1_description"
} > "$here/artifacts/app.yaml"
