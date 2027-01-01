#!/bin/bash
set -e
cd "$(dirname "$0")/.."
case "${1:-}" in
  detect)
    source scripts/feed-r1.sh vision
    source build/r1-env.sh
    exec build/vision_view detect ;;
  track|full)
    # Run the auto-aim pipeline on the SHARED desktop feed: desktop_feed keeps
    # owning the camera and the downlink RX; hero only writes vision frames to
    # the UART and reads image+pose from the feed, so nothing is monopolized.
    source scripts/feed-r1.sh vision
    source build/r1-env.sh
    auto_fire=false
    [ "$1" = full ] && auto_fire=true
    color="${2:-auto}"   # 敌方颜色：red / blue / auto
    sed -e "s/^auto_fire:.*/auto_fire: $auto_fire/" \
        -e 's|^com_port:.*|com_port: "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"|' \
        -e 's/^enable_viz:.*/enable_viz: true/' \
        configs/hero.yaml > "build/hero-$1.yaml"
    echo "use_shared_feed: true" >> "build/hero-$1.yaml"
    echo "ros2_image_scale: 0.75" >> "build/hero-$1.yaml"
    echo "enemy_color: $color" >> "build/hero-$1.yaml"
    exec build/hero "build/hero-$1.yaml" ;;
  ""|--login)
    exec /usr/bin/python3 scripts/vision-launcher.py "$@" ;;
  *) exit 2 ;;
esac
