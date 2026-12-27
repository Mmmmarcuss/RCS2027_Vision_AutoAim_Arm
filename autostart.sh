#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$(readlink -f -- "$0")")"
source build/r1-env.sh
[[ -s "$rknn_lib/librknnrt.so" && -s "$mvs_lib/libMvCameraControl.so" ]] || {
  echo "Missing R1 runtime. Run bash scripts/check_board.sh" >&2
  exit 1
}
mkdir -p logs
set -- "$PWD/build/hero" "${1:-configs/hero.yaml}"
if [[ -n ${SP_TASKSET_CORES:-} ]]; then
  set -- taskset -c "$SP_TASKSET_CORES" "$@"
fi
exec /usr/bin/flock -n -E 73 -F "$PWD/logs/hero.lock" "$@"
