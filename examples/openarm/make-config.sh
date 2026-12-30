#!/usr/bin/env bash
# 이 컴퓨터의 설정 파일을 만든다: app.yaml + 로봇의 몸이 있는 자리.   ./make-config.sh <만들 파일> [simulator]
#   simulator: arms_simulator.yaml · teleop_simulator.yaml 을 읽는다. 진짜 팔에 쓰면 robot 이 켜지지 않는다
#   메시와 URDF 는 복사해 두지 않는다: ROS 2 에 깔린 openarm_description 에서 읽는다. OpenArm 을 띄우는 것과 같은 셸 (install/setup.bash 를 source 한) 에서 부른다
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$here/artifacts/openarm_v1_description/urdf"
{
  echo "extends: ../configs/app.yaml"
  echo "configs:"  # 경로는 이 파일 기준으로 읽힌다
  for name in arms teleop; do echo "  $name: ../configs/$name${2:+_$2}.yaml"; done
  for name in phones sensor_stream; do echo "  $name: ../configs/$name.yaml"; done
  echo "packages:"
  for package in openarm_description openarm_bimanual_moveit_config realsense2_description; do
    if share=$(ros2 pkg prefix --share "$package" 2>/dev/null); then
      echo "  $package: \"$share\""
      if [ "$package" = openarm_description ]; then
        urdf="$here/artifacts/openarm_v1_description/urdf/openarm_v1.urdf"
        xacro "$share/assets/robot/openarm_v1.0/urdf/openarm_v10.urdf.xacro" bimanual:=true > "$urdf.$$" && mv "$urdf.$$" "$urdf"  # 돌고 있는 앱이 반만 쓴 것을 읽지 않게
      fi
    else
      echo "[make-config] ROS 2 package '$package' not found in this shell. The viewer draws its meshes as boxes, robot and simulator do not start without the shape of the arms" >&2
      echo "  $package: \"\""
    fi
  done
  echo "  openarm_v1_description: ./openarm_v1_description"
} > "$1"
