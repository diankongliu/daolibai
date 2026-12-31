# 主机端控制逻辑回归测试

本目录的测试针对 `Pendulum.c` 与 `PID.c` 的**纯控制逻辑**，用桩函数替换 ADC、编码器、按键、LED 和电机驱动，不依赖 STM32 硬件。它用于在无实物时核对：

- 默认 PID 参数与目标值（0.28/0.01/0.36、0.4/0/4、中值 2010）；
- K1 启动门限：ADC 已校准、采样有效、角度严格在 (1510, 2510) 内；
- 1ms 任务、5ms 角度环、50ms 位置环的分频与“内环先、外环后”顺序；
- 串级 PID 输出数值与原始公式一致（含积分累加、微分项、输出限幅）；
- K2/K3 位置目标 ±408 步进与 ±4080 限幅；
- 超限/ADC 失效立即停机、PID 积分与误差历史复位、重启无残留冲击；
- 位置累计使用 `int32_t`；
- 每 1ms 调用 `Key_Tick()`。

**不覆盖**：GPIO/ADC/TIM/UART 的实际寄存器配置、真实中断抢占、OLED 软件 I2C 时序、编码器硬件计数方向、电机功率级与机械稳定性。这些必须在实物上验证，见 `docs/hardware-test.md`。

## 运行方法

在仓库根目录执行（需要主机端 C 编译器，例如 GCC/Clang；Windows 可用 TCC/MSVC）：

```bash
mkdir -p build/host_tests
gcc -std=c11 -Wall -Wextra \
  -Itests/host/stubs -Iother/Common -Iother/Pendulum -Iother/PID \
  -Iother/AD -Iother/Encoder -Iother/Key -Iother/LED -Iother/Motor \
  tests/host/test_pendulum.c other/Pendulum/Pendulum.c other/PID/PID.c \
  -o build/host_tests/test_pendulum
./build/host_tests/test_pendulum
```

期望输出最后一行：`150 checks, 0 failures`，退出码为 0。

## 本次执行记录

- 编译器：TCC 0.9.27（x86_64 Windows，主机端测试用；不是 ARM 固件工具链）
- 结果：`150 checks, 0 failures`
- 构建目录 `build/host_tests/` 已由 `.gitignore` 忽略，测试二进制不入库。

桩头文件 `stubs/stm32f1xx_hal.h` 只提供 `Critical.h` 所需的 PRIMASK 内建空实现；主机测试为单线程，真实临界区与中断抢占安全性需结合代码审查和实物测试确认。
