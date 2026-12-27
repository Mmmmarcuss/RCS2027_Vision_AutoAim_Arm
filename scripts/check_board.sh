#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname "$0")/.."
source build/r1-env.sh
failed=0
check() {
  if "$@"; then printf 'OK   %s\n' "$*"; else printf 'FAIL %s\n' "$*"; failed=1; fi
}
check test "$(uname -m)" = aarch64
check test -s assets/Infantry-v8n_hybrid.rknn
check test -s "$mvs_lib/libMvCameraControl.so"
check test -s "$rknn_lib/librknnrt.so"
check test -x build/hero
check test -x build/camera_test
check test -r "${1:-/dev/gimbal}"
check test -w "${1:-/dev/gimbal}"
if [[ -x build/hero ]]; then
  deps=$(ldd build/hero)
  printf '%s\n' "$deps"
  if grep -q 'not found' <<<"$deps"; then failed=1; fi
  for lib in "$rknn_lib/librknnrt.so" "$mvs_lib/libMvCameraControl.so"; do
    check test "$(awk -v name="${lib##*/}" '$1 == name {print $3}' <<<"$deps")" -ef "$lib"
  done
fi
if command -v systemctl >/dev/null; then
  systemctl is-active r1-vision-init.service || echo "Check R1 USB and performance settings"
fi
if command -v lsusb >/dev/null; then lsusb -t; fi
exit "$failed"
