#!/bin/bash
# Upload OpenCR firmware only (no compile)
#
#   ./upload.sh [port] [file.bin|file.opencr]
#
#   Default port: /dev/opencr, else /dev/ttyACM0
#   Default file: the newest *.ino.bin under firmware/build/
#
# A .bin gets the .opencr header via ROBOTIS opencr_ld_shell make before uploading.
# Install: ./setup.sh, compile: ./compile.sh, all at once: ./setup_compile_upload.sh
set -euo pipefail
source "$(cd "$(dirname "$0")" && pwd)/common.sh"

need_uploader

port=${1:-$(default_port)}
artifact=${2:-}

if [ -z "$artifact" ]; then
  artifact=$(find "$BUILD_DIR" -type f -name '*.ino.bin' -printf '%T@ %p\n' 2>/dev/null \
    | sort -nr | head -1 | cut -d' ' -f2- || true)
  [ -n "$artifact" ] || {
    echo "FAIL: no compiled firmware ($BUILD_DIR/*/*.ino.bin) → run ./compile.sh first"
    exit 1
  }
fi

artifact=$(cd "$(dirname "$artifact")" && pwd)/$(basename "$artifact")
[ -f "$artifact" ] || { echo "FAIL: file not found: $artifact"; exit 1; }
[ -e "$port" ] || { echo "FAIL: port not found: $port (ls -l /dev/opencr /dev/ttyACM*)"; exit 1; }

# Upload breaks if another program (ROS driver, serial monitor, test-firmware) holds the port
holders=$(fuser "$port" 2>/dev/null || true)
if [ -n "$holders" ]; then
  echo "FAIL: $port in use (pid:$holders) → stop that program first (e.g. the srf engine)"
  exit 1
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

case "$artifact" in
  *.opencr)
    cp "$artifact" "$work/upload.opencr"
    ;;
  *.bin)
    name=$(basename "$artifact")
    name=${name%.ino.bin}
    name=${name%.bin}
    cp "$artifact" "$work/$name.bin"
    echo "=== .bin → .opencr ($artifact)"
    (cd "$work" && "$LD_SHELL" make "$name.bin" "$name" "V$(date +%y%m%d%H%M)")
    [ -f "$work/$name.opencr" ] || { echo "FAIL: .opencr conversion failed"; exit 1; }
    ;;
  *)
    echo "FAIL: only .bin or .opencr files are supported: $artifact"
    exit 1
    ;;
esac

if [ -f "$work/upload.opencr" ]; then
  opencr="$work/upload.opencr"
else
  opencr="$work/$name.opencr"
fi

echo "=== upload: $artifact → $port"
# opencr_ld_shell waits forever if the board doesn't respond → time limit
timeout 120 "$LD_SHELL" "$port" 115200 "$opencr" 1 || {
  echo "FAIL: upload failed / no response ($port)"
  echo "  - check that the port is the OpenCR (ls -l /dev/opencr /dev/ttyACM*)"
  echo "  - check permissions (dialout group) and that ROS/a serial monitor isn't holding the port"
  echo "  - hold OpenCR SW2 and press RESET → retry in bootloader mode"
  exit 1
}
echo "OK: upload done ($artifact → $port)"
