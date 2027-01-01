# R1 桌面共享采集

从项目根目录编译以下目标，桌面入口仍然使用 scripts 下原有的四个启动脚本。

```bash
cmake -S . -B build
cmake --build build -j2 --target desktop_feed desktop_preview hero_capture imu_return imu_monitor feed_probe
source build/r1-env.sh
python3 tests/feed_smoke.py
```

测试使用独立 tmpfs 目录、虚拟串口和合成图像。不会打开真实相机或串口。测试需要 Python 3.8 以上。

四个不同的桌面工具可按任意顺序打开。每种窗口最多一个实例。外参工具会顺带打开姿态监视器。单开监视器只访问串口，单开预览只访问相机。外参和回中都需要相机与姿态。最后一个订阅者离开后释放相应设备，服务空闲约 8 秒退出。服务意外停止时关闭并重新打开工具。

- scripts/feed-r1.sh 启动同一用户的 desktop_feed。运行文件在 /dev/shm/rm27-$UID，日志在 build/desktop-feed.log。桌面沿用 4 ms 曝光、增益 16，取自 hero.yaml 的临时副本。各窗口不能独立切换曝光。
- 本地 SOCK_SEQPACKET 的 C、B、I 分别表示图像、图像与姿态、原始串口流。IMU 原始流经 socket 分发，监视器用现有解析器记录历史。慢监视器发送队列满时会断开，避免影响采集。
- 相机线程给图像配对姿态。服务沿用 State 最多 128 个测量的历史，四个共享内存槽保存图像、单调时间、姿态和重连代次。写入及读取同一槽时用文件区间锁互斥。各窗口读取最新帧到本地，允许跳过中间帧。串口重连或计时回退后重新记录回中基准，外参按 N 换组。
- 原有命令行直接采集方式仍可用。不要同时开独立访问硬件的程序，例如 camera_test、hero 或其他项目的快捷方式。运行独立程序前退出全部采集窗口。
