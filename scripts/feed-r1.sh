#!/bin/bash
# Source from a launcher in the project root. Each tool has its own instance lock.
set -e
export RM27_FEED_DIR="/dev/shm/rm27-$UID"
unset RM27_SIM_CAMERA
umask 077
mkdir -p "$RM27_FEED_DIR"
[[ -O "$RM27_FEED_DIR" && ! -L "$RM27_FEED_DIR" ]] || exit 1
chmod 700 "$RM27_FEED_DIR"
exec 8>"$RM27_FEED_DIR/$1.lock"
flock -n 8 || exit 0
(
  exec 9>"$RM27_FEED_DIR/start"
  flock 9
  if flock -n "$RM27_FEED_DIR/lock" true; then
    sed -e 's/^exposure_ms:.*/exposure_ms: 4/' -e 's/^gain:.*/gain: 16/' configs/hero.yaml > build/desktop-camera.yaml
    ( source build/r1-env.sh
      exec setsid build/desktop_feed build/desktop-camera.yaml
    ) 8>&- 9>&- </dev/null >build/desktop-feed.log 2>&1 &
  fi
  for i in {1..100}; do
    if [[ -S "$RM27_FEED_DIR/bus" ]] && ! flock -n "$RM27_FEED_DIR/lock" true; then exit 0; fi
    sleep .05
  done
  zenity --error --text="采集服务启动失败，请查看 build/desktop-feed.log"
  exit 1
)
