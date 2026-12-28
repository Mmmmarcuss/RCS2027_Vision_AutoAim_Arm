#!/bin/bash
set -e
cd /userdata/rm_dev/Marcus_Vision_AutoAim
focus_preview() {
  /usr/bin/python3 - <<'PY'
import gi,time
gi.require_version("Wnck","3.0")
gi.require_version("Gtk","3.0")
from gi.repository import Wnck,Gtk,Gdk
s=Wnck.Screen.get_default()
s.force_update()
for w in s.get_windows():
    if w.get_name()=="img" and w.get_class_group_name().lower()=="camera_test":
        w.set_geometry(Wnck.WindowGravity.STATIC,Wnck.WindowMoveResizeMask.X | Wnck.WindowMoveResizeMask.Y,225,30,0,0)
        w.activate(int(time.monotonic()*1000)&0xffffffff)
        Gdk.flush()
        break
PY
}
if pgrep -x camera_test >/dev/null; then
  focus_preview
  exit 0
fi
exec 9>"$XDG_RUNTIME_DIR/r1-camera-preview.lock"
flock -n 9 || exit 0
if [[ ! -x build/camera_test || ! -r build/r1-env.sh ]]; then
  zenity --error --text="请先编译 camera_test"
  exit 1
fi
source build/r1-env.sh
sed 's/^exposure_ms:.*/exposure_ms: 4/;s/^gain:.*/gain: 16/' configs/camera.yaml > "$XDG_RUNTIME_DIR/r1-camera-preview.yaml"
mkdir -p logs
(sleep 3; focus_preview) 9>&- &
exec build/camera_test -c="$XDG_RUNTIME_DIR/r1-camera-preview.yaml" -d
