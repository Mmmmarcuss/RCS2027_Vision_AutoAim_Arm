# RM27 离线回归测试

从工程根目录运行。Windows 可用 VS 2022 的 x64 Native Tools Command Prompt。Linux 可用已有的 CMake 和 C++17 编译器。

```sh
cmake -S tests/regression -B build/regression-release -DCMAKE_BUILD_TYPE=Release -DCMAKE_TRY_COMPILE_CONFIGURATION=Release
cmake --build build/regression-release --config Release
ctest --test-dir build/regression-release -C Release --output-on-failure
```

用 `ctest --test-dir build/regression-release -C Release -R feedback --output-on-failure` 单跑通信测试。将 feedback 换成 pitch 可单跑俯仰保护。

- protocol.existing 运行已有的协议测试。
- feedback.reserved 遍历全部 256 种状态字节，验证仅解释 bit0 和 bit3，保留原始帧，并检查保留位变化不会撤销已有结果。
- feedback.speed 检查 14 m/s 下限，heartbeat 检查同一时间戳下失效后旧结果不能恢复，raw 检查 34 字节帧的全部 33 种拆分位置、原始字节及俯仰符号。
- feedback 检查标志矛盾、非有限值、重复包、冻结、断线、主控从零重新计时和正常回绕。模拟重启时先发倒退序号，等待超过 50 ms 后接收新时间基准，再等下一份新姿态。旧结果不得恢复。这里没有假定能通过一个倒退包立即识别重启。
- pitch 使用虚拟上下限 −0.2 和 +0.3 rad。配置时从源码提取 apply_pitch_guard 与 limit_min_max 的函数体，替代日志和向量依赖。函数签名或大括号排版变化时需检查 CMake 提取规则。非法传感器值、断线和非有限输出分别在 State 和 encode 中检查，不代表限幅函数能单独处理所有异常。
- 测试不读取设备，不加载实车配置，不发串口命令。模拟状态在内存中先产生有效结果，以免台架总开关掩盖异常。未覆盖真实机械限位、执行机构或 USB 时延。

## 扩展

同一模块新增场景时在对应 cpp 中加入同名分支，在 CMakeLists.txt 的 suite 参数末尾登记。新模块可添加同名 cpp，使用 `suite(module case1 case2)` 注册。程序接收一个场景名，通过返回 0，失败返回非零。重新构建并运行 CTest 即可。
