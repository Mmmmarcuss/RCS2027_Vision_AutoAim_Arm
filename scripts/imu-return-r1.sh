#!/bin/bash
set -e
cd "$(dirname "$0")/.."
title="IMU 回中测试"
fail() { zenity --error --title="$title" --text="$1"; exit 1; }
[[ -x build/imu_return && -r build/r1-env.sh ]] || fail "请先编译 imu_return。"
source scripts/feed-r1.sh return
font=$(fc-match -f "%{file}" "Noto Sans CJK SC")
[[ -r $font ]] || fail "未找到中文字体。"
source build/r1-env.sh
mkdir -p logs/imu-return || fail "无法创建测试记录目录 logs/imu-return。"
log=build/imu-return.log
if ! ( : > "$log" ); then fail "无法创建程序日志 $log。"; fi
{
  if build/imu_return configs/hero.yaml "$font"; then
    exit 0
  else
    rc=$?
    echo "imu_return exit code: $rc"
  fi
} >>"$log" 2>&1
cp "$log" build/imu-return-last-error.log
if [[ $rc == 139 ]]; then
  fail "程序发生段错误（139）。详细记录见 build/imu-return-last-error.log。"
fi
fail "回中测试退出（代码 $rc）。详细记录见 build/imu-return-last-error.log。"
