# 主机端回归测试

本目录有两套**纯逻辑**测试，用桩函数替换 ADC、编码器、按键、LED 和电机驱动，不依赖 STM32 硬件：

| 测试 | 覆盖 |
|---|---|
| `test_pendulum.c` | 原 PID/串级控制状态机、5/50ms 时序、目标、停机复位、PID 公式（150 项） |
| `test_state.c` | 新增四维状态换算、窗口/低通、首次差分、ADC 失效、N+1 间隙阈值边界、盲区/包络/跳变/尖峰锁存、近竖直武装、K4/State_Reset 门限、恢复与快照（243 项） |

**不覆盖**：GPIO/ADC/TIM/UART 的实际寄存器配置、真实中断抢占、OLED 软件 I2C 时序、编码器硬件计数方向、电机功率级、机械稳定性、真实盲区浮空电压，以及 DWT 的实物耗时测量。这些需在目标板上验证，见 `docs/hardware-test.md` 与 `docs/state.md`。

## 运行方法

在仓库根目录执行（需要主机端 C 编译器，例如 GCC/Clang；Windows 可用 TCC/MSVC）：

```bash
mkdir -p build/host_tests

# 1) 原控制逻辑
gcc -std=c11 -Wall -Wextra \
  -Itests/host/stubs -Iother/Common -Iother/Pendulum -Iother/PID \
  -Iother/AD -Iother/Encoder -Iother/Key -Iother/LED -Iother/Motor \
  tests/host/test_pendulum.c other/Pendulum/Pendulum.c other/PID/PID.c \
  -o build/host_tests/test_pendulum
./build/host_tests/test_pendulum

# 2) State 状态采集（需同时链接真实 Pendulum.c/PID.c，因为 State 从 Pendulum 快照取数据）
gcc -std=c11 -Wall -Wextra \
  -Itests/host/stubs -Iother/Common -Iother/State -Iother/Pendulum -Iother/PID \
  -Iother/AD -Iother/Encoder -Iother/Key -Iother/LED -Iother/Motor \
  tests/host/test_state.c other/Pendulum/Pendulum.c other/PID/PID.c other/State/State.c \
  -lm -o build/host_tests/test_state
./build/host_tests/test_state
```

期望输出：

- `test_pendulum`：`150 checks, 0 failures`
- `test_state`：`243 checks, 0 failures`

合计 `393 checks`。

## State 测试覆盖的键用例

- 初始状态、通道单位、`Location=±102/408` 对应 `±π/2` / `2π`（开启 wrap 时为 0）；
- 第一个有效 `alpha` 样本 `alpha_dot` 无效；第二个样本首差分直接初始化 LPF；
- 第三/第四个样本的原始差分与一阶低通数值（`alpha=1-exp(-2πfcT)`）；
- `theta_dot` 的前 9 个 1ms 样本无效，第 10 个窗口填满后有效，数值与 10ms 平均、LPF 对照；
- 单拍编码器增量 13 > 12 counts/ms 的尖峰：theta/theta_dot 锁存无效、窗口清零；必须受控恢复，下一拍 theta 才从 Location 重建、10ms 后 theta_dot 恢复；
- ADC 转换失败一拍：alpha/alpha_dot 无效、theta 不受影响、恢复后首拍只重建 alpha、第二拍重建速度；跨间隙大跳变仍触发锁存；
- ADC 连续缺失 N 拍 → 实际间隔 N+1 周期的边界：N=1/5/9/15，140/141、422/423、704/705 码；验证 0.2/0.6/1.0 rad 阈值以及 10 拍封顶（N=15 时 705 码仍锁存）；
- ADC 连续失效 5 拍后移动 200 码（0.284 rad < 6×0.1 rad）：按 N+1 周期缩放阈值后正常恢复；
- 启动/Reset 后近竖直武装：典型盲区浮空值 1883 不直接成为有效 alpha；进入 ±64 码窗口后才输出 alpha；
- 工作包络：以 50 码/拍缓慢越过 150°（单拍不触发跳变）时被包络锁存，锁存后回中值仍无效；
- 盲区边界（raw=4）锁存，此后 raw=1883 这类“看似正常的盲区中值”仍保持无效；需回近竖直后受控恢复并重新武装；
- 80 码/1ms（≈0.1135 rad/1ms > 0.1 rad）摆角跳变锁存；必须显式 Reset；
- `State_CalibrateThetaZero()` 只改 State 零点，不改 `Location`；直接调用 `State_Update1ms()` 不触发任何 AD/Encoder 读取；
- K4/`State_Reset()` 门限：PID 运行中拒绝、摆杆非竖直拒绝、ADC 失效拒绝；仅 PID 停止+ADC 有效+近竖直窗口才返回 true；成功/失败均不影响 PID、LED/电机状态，成功时不清除计数/零点，下一拍重新武装；
- `sample_count` 递增、`State_Reset` 保留计数、各 `valid_mask`/`status` 位。

## 本次执行记录

- 编译器：TCC 0.9.27（x86_64 Windows，主机端测试用；不是 ARM 固件工具链）
- `test_pendulum`：`150 checks, 0 failures`（`test_state` 改动前后均通过）
- `test_state`：`243 checks, 0 failures`
- 构建目录 `build/host_tests/` 已由 `.gitignore` 忽略，测试二进制不入库。

桩头文件 `stubs/stm32f1xx_hal.h` 只提供 `Critical.h` 所需的 PRIMASK 内建空实现；主机测试为单线程，真实临界区与中断抢占安全性需结合代码审查和实物测试确认。`test_state.c` 的 ADC 失效/盲区/尖峰是用桩数据模拟的，不能替代真实传感器盲区与 DWT 耗时测试。
