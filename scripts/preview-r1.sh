#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source scripts/feed-r1.sh preview
source build/r1-env.sh
exec build/desktop_preview
