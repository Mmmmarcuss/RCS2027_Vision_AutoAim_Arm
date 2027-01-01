#!/bin/bash
set -e
cd "$(dirname "$0")/.."
case "${1:-}" in
  detect|track)
    mode=$1
    source scripts/feed-r1.sh vision
    source build/r1-env.sh
    exec build/vision_view "$mode" ;;
  ""|--login)
    exec /usr/bin/python3 scripts/vision-launcher.py "$@" ;;
  *) exit 2 ;;
esac
