#!/bin/bash
# Install + compile + upload OpenCR firmware in one go
#
#   ./setup_compile_upload.sh [port] [sketch-dir]
#
#   Default port: /dev/opencr, else /dev/ttyACM0
#   Default sketch: the only *.ino under this folder
#
# Individual steps:
#   ./setup.sh       # install tools
#   ./compile.sh     # build .bin
#   ./upload.sh      # upload .bin/.opencr
#   sudo cp ../udev/99-opencr.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger  # stable /dev/opencr name (once)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"

port=${1:-$(default_port)}
sketch=${2:-}

echo "########## 1/3 setup ##########"
"$HERE/setup.sh"

echo "########## 2/3 compile ##########"
if [ -n "$sketch" ]; then
  "$HERE/compile.sh" "$sketch"
else
  "$HERE/compile.sh"
fi

echo "########## 3/3 upload ##########"
"$HERE/upload.sh" "$port"
