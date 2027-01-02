#!/bin/bash
# Compile OpenCR firmware only (no upload)
#
#   ./compile.sh [sketch-dir]
#
# Default sketch: the only *.ino under this folder
# Output: firmware/build/<sketch>/<sketch>.ino.bin
#
# Upload with ./upload.sh; to install + compile + upload in one go, ./setup_compile_upload.sh
set -euo pipefail
source "$(cd "$(dirname "$0")" && pwd)/common.sh"

need_arduino

sketch=${1:-}
if [ -z "$sketch" ]; then
  found=("$HERE"/*/*.ino)
  [ "${#found[@]}" = 1 ] && [ -e "${found[0]}" ] \
    || { echo "FAIL: specify a sketch: ./compile.sh <sketch-dir>"; exit 1; }
  sketch=$(dirname "${found[0]}")
fi
sketch=$(cd "$sketch" && pwd)
name=$(basename "$sketch")
out="$BUILD_DIR/$name"

rm -rf "$out"
mkdir -p "$out"

echo "=== compile: $sketch"
# DynamixelSDK ships in the OpenCR board core (libraries/), so no separate install or path
arduino-cli compile --fqbn "$FQBN" --output-dir "$out" "$sketch"

bin="$out/$name.ino.bin"
[ -f "$bin" ] || { echo "FAIL: no compile output: $bin"; exit 1; }
echo "OK: compile done ($bin)"
