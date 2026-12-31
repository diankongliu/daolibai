# 主机端回归测试

本目录有三套**纯逻辑**测试，用桩函数替换 ADC、编码器、按键、LED、电机驱动和
USART1 中断发送，不依赖 STM32 硬件：

| 测试 | 覆盖 |
|---|---|
| `test_pendulum.c` | 原 PID/串级控制状态机、5/50ms 时序、目标、停机复位、PID 公式（150 项） |
| `test_state.c` | 新增四维状态换算、窗口/低通、首次差分、ADC 失效、N+1 间隙阈值边界、盲区/包络/跳变/尖峰锁存、近竖直武装、K4/State_Reset 门限、恢复与快照（243 项） |
| `test_telemetry.c` | **第三阶段新增**：协议 v1 编码/CRC/黄金向量、5ms 采集与同拍对齐、实际 PWM/诊断标志、环形缓冲区满/回绕/丢帧、非阻塞 IT 发送、HAL 忙重试、发送完成回调丢失自愈、诊断快照（551 项） |

**不覆盖**：GPIO/ADC/TIM/UART 的实际寄存器配置、真实 USART 电气与 230400 时序、真实
中断抢占、HAL UART IT 链式续发的硬件行为、DWT 实物耗时、OLED 软件 I2C 时序、编码器
硬件计数方向、电机功率级/真实 GPIO/CCR 转换、机械稳定性、真实盲区浮空电压。这些需
在目标板上验证，见 `docs/hardware-test.md`、`docs/state.md` 与 `docs/telemetry.md`。

## 运行方法

在仓库根目录执行（需要主机端 C 编译器，例如 GCC/Clang；Windows 可用 TCC/MSVC）。
下面的命令以 GCC 为例；TCC 0.9.27 没有独立的 `libm`，使用 TCC 时去掉 `-lm` 即可。

```bash
mkdir -p build/host_tests

# 1) 原控制逻辑（150 项）
gcc -std=c11 -Wall -Wextra \
  -Itests/host/stubs -Iother/Common -Iother/Pendulum -Iother/PID \
  -Iother/AD -Iother/Encoder -Iother/Key -Iother/LED -Iother/Motor \
  tests/host/test_pendulum.c other/Pendulum/Pendulum.c other/PID/PID.c \
  -o build/host_tests/test_pendulum
./build/host_tests/test_pendulum

# 2) State 状态采集（243 项，需同时链接真实 Pendulum.c/PID.c）
gcc -std=c11 -Wall -Wextra \
  -Itests/host/stubs -Iother/Common -Iother/State -Iother/Pendulum -Iother/PID \
  -Iother/AD -Iother/Encoder -Iother/Key -Iother/LED -Iother/Motor \
  tests/host/test_state.c other/Pendulum/Pendulum.c other/PID/PID.c other/State/State.c \
  -lm -o build/host_tests/test_state
./build/host_tests/test_state

# 3) 第三阶段遥测（551 项）。主机测试关闭 DWT profile；真实 Pendulum/PID/State/Telemetry
#    链接 UART IT/ADC/Encoder/Key/LED/Motor 桩（见 tests/host/stubs 与 test_telemetry.c）。
gcc -std=c11 -Wall -Wextra -DTELEMETRY_TIMING_PROFILE_ENABLE=0 \
  -Itests/host/stubs -Iother/Common -Iother/Telemetry -Iother/State \
  -Iother/Pendulum -Iother/PID -Iother/AD -Iother/Encoder -Iother/Key \
  -Iother/LED -Iother/Motor \
  tests/host/test_telemetry.c other/Pendulum/Pendulum.c other/PID/PID.c \
  other/State/State.c other/Telemetry/Telemetry.c \
  -lm -o build/host_tests/test_telemetry
./build/host_tests/test_telemetry
```

期望输出：

- `test_pendulum`：`150 checks, 0 failures`
- `test_state`：`243 checks, 0 failures`
- `test_telemetry`：`telemetry: 551 checks, 0 failures`

合计 **944 项检查，0 失败**。

Windows + TCC 的实际命令示例（本仓库验证所用，TCC 路径按本机调整）：

```powershell
$tcc = "C:\Tools\tcc\tcc\tcc.exe"
mkdir build\host_tests -Force
& $tcc -std=c11 -Wall -Wextra -DTELEMETRY_TIMING_PROFILE_ENABLE=0 `
  -Itests/host/stubs -Iother/Common -Iother/Telemetry -Iother/State `
  -Iother/Pendulum -Iother/PID -Iother/AD -Iother/Encoder -Iother/Key `
  -Iother/LED -Iother/Motor `
  tests/host/test_telemetry.c other/Pendulum/Pendulum.c other/PID/PID.c `
  other/State/State.c other/Telemetry/Telemetry.c `
  -o build/host_tests/test_telemetry.exe
.\build\host_tests\test_telemetry.exe
```

`stubs/stm32f1xx_hal.h` 提供最小 PRIMASK 内建空实现以及 UART IT 类型/常量；
`stubs/usart.h` 声明 `huart1`；`test_telemetry.c` 实现内存版 `HAL_UART_Transmit_IT`
和 `Motor_GetAppliedPWM` 桩。`Telemetry.c` 不包含阻塞 HAL 发送接口，因此若误用阻塞
发送会在主机测试/固件编译阶段暴露。

## 遥测测试覆盖的键用例

- CRC-16/CCITT-FALSE：`"123456789" → 0x29B1`；协议文档第 8 节 42 字节黄金向量逐字节
  一致，CRC 输入覆盖 `version..payload`；负 PWM/浮点/回绕序号/极端整数正确小端编码。
- 编码边界：容量不足 41B、空样本/空输出返回 0；reserved 强制 0；不越界写。
- 采集节拍：前 4ms 不产帧，第 5ms 首帧 `timestamp=5, seq=1`；第 10ms 第二帧四维有效；
  未调用 `Process` 前不触碰 UART（1ms 中断只入队）。
- 同拍对齐：启动后第 10ms 帧同时给出 `PID_RUNNING|ANGLE_LOOP_UPDATED|ADC_VALID`、
  `theta` 对应 2050 码、`pwm_applied=-26`（手算 PID 与实际 Motor 桩一致）；第 55ms
  帧有 `POSITION_LOOP_UPDATED`；ADC 失败保护停机那一帧给出 `SAFETY_STOP_TRIGGERED`、
  `pwm_applied=0`、原始 ADC 保留上一有效码、`ADC_SAMPLE_INVALID` 置位。
- 保护停机事件跨帧：ADC 在非遥测拍（第 8ms）失败时控制立即停机；事件计数保留到
  下一遥测帧（第 10ms）报告 `SAFETY_STOP_TRIGGERED=1`、`pwm_applied=0`、`PID_RUNNING=0`；
  再下一帧（第 15ms）事件位自动清除、不重复。覆盖停机拍不落在 5ms 采样网格的 4/5 相位。
- 保护停机事件顺延：先填满 4096B 环（97 帧），在第 486ms 非帧拍保护停机、第 490ms
  带事件的帧因环满被丢弃；排空环后第 495ms 帧（seq 99）仍报告 `SAFETY_STOP_TRIGGERED`，
  第 500ms 帧（seq 100）清除。验证 `s_reportedSafetyStops` 只在成功入队后推进。
- 环形缓冲区：100 帧不消费时入队 97、丢 3，高水位 4074B；首块 128B 后链式发送共
  32 块、4074B；环读写指针回绕后继续产生 seq 101/102 且帧完整。
- 非阻塞/恢复：`Process` 启动一块即返回（`tx_busy=1`）；HAL_BUSY 不消费数据、计
  `tx_errors`，重试成功；HAL 被外部占用（`gState=BUSY_TX`）不发送不丢数据；发送完成
  回调丢失而 HAL 已 READY 时下一次 `Process` 自愈补记。
- 诊断：`Telemetry_Init` 重置时间/序号/环/统计；`Telemetry_GetDiagnostics(NULL)` 安全；
  所有计数与高水位按预期更新；DWT 字段在 profile 关闭时为 0。

## 本次执行记录

- 日期：2026-12-31
- 编译器：TCC 0.9.27（x86_64 Windows，主机端测试；不是 ARM 固件工具链）
- `test_pendulum`：`150 checks, 0 failures`
- `test_state`：`243 checks, 0 failures`（Pendulum.c 改动后回归）
- `test_telemetry`：`551 checks, 0 failures`
- 合计：`944 checks, 0 failures`
- 构建目录 `build/host_tests/` 已由 `.gitignore` 忽略，测试二进制不入库。
- 同环境使用 STM32CubeCLT 1.18.0 完成 Release/Debug 固件编译，结果见
  [docs/build.md](../../docs/build.md) 与 [docs/telemetry.md](../../docs/telemetry.md)。

主机测试为单线程，桩不模拟真实中断抢占；真实临界区、UART ISR 抢占、DWT 周期与
实物控制稳定性仍需按 [docs/telemetry.md](../../docs/telemetry.md) 第 8 节上板验证。
