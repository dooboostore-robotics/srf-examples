#!/usr/bin/env bash
# Builds the program of a real robot for a Raspberry Pi (Ubuntu 26.04, arm64) on this PC, in Docker → build-aarch64/snake_formation_robot.stripped
#   JOBS=8 ./tools/cross/build-robot.sh      then ./deploy.sh user@robot
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
app="$(cd "$here/../.." && pwd)"
root="$(cd "$app/../.." && pwd)"  # libs/ is needed too
image=srf-cross-aarch64
docker image inspect "$image" > /dev/null 2>&1 || docker build -t "$image" "$here"
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -e JOBS="${JOBS:-$(nproc)}" -e ROBOT_ONLY=ON -e BUILD_DIR="$app/build-aarch64" -v "$root:$root" -w "$app" "$image" \
  bash -c './build.sh robot && aarch64-linux-gnu-strip -o build-aarch64/snake_formation_robot.stripped build-aarch64/snake_formation_robot && file build-aarch64/snake_formation_robot.stripped'
