#!/bin/bash
# Install OpenCR tools (once, or when the environment changes)
#
#   ./setup.sh
#
# Installs:
#   - arduino-cli, OpenCR board core (includes DynamixelSDK)
#   - ARM: system arm-none-eabi-gcc + ROBOTIS opencr_ld_shell
#   - x86: replace the OpenCR core's opencr_gcc with links to system gcc
set -euo pipefail
source "$(cd "$(dirname "$0")" && pwd)/common.sh"

echo "=== apt packages ($ARCH)"
pkgs=(curl ca-certificates bzip2)
if [ "$ARCH" = arm ]; then
  pkgs+=(gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib)
  if [ "$(uname -m)" = aarch64 ]; then
    # opencr_ld_shell_arm is a 32-bit (armhf) binary → needs libc6:armhf.
    # Ubuntu 26.04: arm64 is on archive.ubuntu.com, armhf only on ports.ubuntu.com →
    # pin existing sources to arm64 and fetch armhf from ports (otherwise apt update fails with armhf 404).
    $SUDO dpkg --add-architecture armhf
    for f in /etc/apt/sources.list.d/*.sources; do
      grep -q '^Architectures:' "$f" || $SUDO sed -i 's/^Types: .*/&\nArchitectures: arm64/' "$f"
    done
    armhf_src=/etc/apt/sources.list.d/ubuntu-ports-armhf.sources
    [ -f "$armhf_src" ] || $SUDO tee "$armhf_src" >/dev/null <<EOF2
Types: deb
URIs: http://ports.ubuntu.com/ubuntu-ports/
Suites: $(lsb_release -cs) $(lsb_release -cs)-updates $(lsb_release -cs)-security
Components: main universe
Architectures: armhf
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF2
  fi
  pkgs+=(libc6:armhf)
fi
$SUDO apt-get update
$SUDO apt-get install -y --no-install-recommends "${pkgs[@]}"

echo "=== arduino-cli"
if ! command -v arduino-cli >/dev/null 2>&1; then
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh \
    | $SUDO env BINDIR=/usr/local/bin sh
fi
# Also pick up an arduino-cli already installed in ~/bin
[ -x "$HOME/bin/arduino-cli" ] && export PATH="$HOME/bin:$PATH"

arduino-cli config init --overwrite
arduino-cli config add board_manager.additional_urls "$BOARD_URL"
arduino-cli core update-index

echo "=== OpenCR board core"
data=$(arduino-cli config get directories.data)
if [ "$ARCH" = x86 ]; then
  arduino-cli core install OpenCR:OpenCR
  # ROBOTIS 32-bit toolchain can't run on 64-bit Ubuntu → link system gcc
  rm -rf "$data/packages/OpenCR/tools/opencr_gcc/5.4.0-2016q2/bin"
  mkdir -p "$data/packages/OpenCR/tools/opencr_gcc/5.4.0-2016q2/bin"
  for f in /usr/bin/arm-none-eabi-*; do
    ln -sf "$f" "$data/packages/OpenCR/tools/opencr_gcc/5.4.0-2016q2/bin/"
  done
elif [ ! -d "$data/packages/OpenCR/hardware/OpenCR/$OPENCR_VERSION" ]; then
  # ARM: install the board package manually + link system gcc
  # NOTE: the release file is named .tar.bz2 but is gzip → xzf
  tmp=$(mktemp -d)
  curl -fsSL "https://github.com/ROBOTIS-GIT/OpenCR/releases/download/$OPENCR_VERSION/opencr.tar.bz2" \
    -o "$tmp/opencr.tar.bz2"
  echo "$OPENCR_SHA256  $tmp/opencr.tar.bz2" | sha256sum -c -
  tar xzf "$tmp/opencr.tar.bz2" -C "$tmp"
  mkdir -p "$data/packages/OpenCR/hardware/OpenCR/$OPENCR_VERSION" \
    "$data/packages/OpenCR/tools/opencr_gcc/5.4.0-2016q2/bin"
  cp -a "$tmp/opencr/." "$data/packages/OpenCR/hardware/OpenCR/$OPENCR_VERSION/"
  ln -sf /usr/bin/arm-none-eabi-* "$data/packages/OpenCR/tools/opencr_gcc/5.4.0-2016q2/bin/"
  rm -rf "$tmp"
fi

echo "=== OpenCR core patch: min/max macros (clash with gcc 14 newlib C++ headers)"
# The core's wiring_constants.h min(a,b)/max(a,b) macros break std::min(a,b,comp) in <map> etc., so
# DynamixelSDK fails to compile (Ubuntu 26.04 gcc-arm-none-eabi 14). In C++ replace them with template functions
# (as ArduinoCore-API does). C files keep the original macros.
wc_h="$data/packages/OpenCR/hardware/OpenCR/$OPENCR_VERSION/cores/arduino/wiring_constants.h"
if [ -f "$wc_h" ] && ! grep -q 'tool-patch: minmax2' "$wc_h"; then
  python3 - "$wc_h" <<'PY'
import re, sys
p = sys.argv[1]
s = open(p).read()
orig = """#ifndef min
#define min(a,b) ((a)<(b)?(a):(b))
#endif // min

#ifndef max
#define max(a,b) ((a)>(b)?(a):(b))
#endif // max
"""
new = """// tool-patch: minmax2 — templates instead of macros in C++ (avoids clashing with std headers like <map>).
// This header is sometimes included inside an outer extern "C" block, so wrap it in extern "C++".
#ifdef __cplusplus
extern "C++" {
template<class T, class L>
auto min(const T& a, const L& b) -> decltype((b < a) ? b : a) { return (b < a) ? b : a; }
template<class T, class L>
auto max(const T& a, const L& b) -> decltype((b < a) ? b : a) { return (a < b) ? b : a; }
}
#else
#ifndef min
#define min(a,b) ((a)<(b)?(a):(b))
#endif // min
#ifndef max
#define max(a,b) ((a)>(b)?(a):(b))
#endif // max
#endif
"""
if orig in s:
    s = s.replace(orig, new)
else:  # overwrite an earlier patch version (minmax)
    s, n = re.subn(r"// tool-patch: minmax .*?#endif // max\n#endif\n", lambda m: new, s, flags=re.S)
    assert n == 1, "wiring_constants.h format is not as expected"
open(p, "w").write(s)
PY
  echo "patched: $wc_h"
fi

echo "=== opencr_ld_shell ($ARCH)"
# Named .tar.bz2 but the content is gzip → download to a file and let tar detect the format
mkdir -p "$TOOLS_DIR"
curl -fsSL "$OPENCR_UPDATE_URL" -o "$TOOLS_DIR/opencr_update.tar"
tar xf "$TOOLS_DIR/opencr_update.tar" -C "$TOOLS_DIR" --strip-components=1 \
  opencr_update/opencr_ld_shell_arm opencr_update/opencr_ld_shell_x86
rm -f "$TOOLS_DIR/opencr_update.tar"
chmod +x "$TOOLS_DIR"/opencr_ld_shell_*

arduino-cli board details --fqbn "$FQBN" >/dev/null
echo "OK: setup done ($ARCH, $LD_SHELL)"
echo "Next: sudo cp ../udev/99-chameleon.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger  (stable /dev/opencr_left and /dev/opencr_right names + permissions, once)"
echo "If serial permission is denied: sudo usermod -aG dialout \$USER  (re-login required)"
