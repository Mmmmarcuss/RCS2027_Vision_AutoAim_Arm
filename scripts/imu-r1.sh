#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source scripts/feed-r1.sh imu
exec /usr/bin/python3 scripts/imu_view.py shared
