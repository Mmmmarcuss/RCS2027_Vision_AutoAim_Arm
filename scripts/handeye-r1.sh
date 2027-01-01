#!/bin/bash
set -e
cd "$(dirname "$0")/.."
title="相机外参标定"
fail() { zenity --error --title="$title" --text="$1"; exit 1; }
source scripts/feed-r1.sh handeye
bash scripts/imu-r1.sh 8>&- >build/group-imu.log 2>&1 &
source build/r1-env.sh
build/hero_capture configs/hero.yaml >build/group-camera.log 2>&1 || fail "启动失败，请查看 build/group-camera.log"
root=assets/img_with_q/handeye
[[ -d $root/group_05 ]] || exit 0
files=("$root"/group_05/*.jpg)
(( ${#files[@]} >= 6 )) || exit 0
zenity --question --title="$title" --text="是否计算所有可用组？第 5 组仅用于独立验证。结果只保存到 candidate.yaml，不改运行配置。" || exit 0
(
  if OPENBLAS_NUM_THREADS=1 python3 -B calibration/grouped_handeye.py >build/group-result.log 2>&1; then
    echo 100
  else
    echo 100
    exit 1
  fi
) | zenity --progress --pulsate --no-cancel --auto-close --title="$title" --text="正在识别角点并联合求解…" || true
zenity --text-info --title="外参标定结果" --filename=build/group-result.log --width=680 --height=350
