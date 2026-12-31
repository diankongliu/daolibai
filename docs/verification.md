# 验证记录摘要

本页只汇总可复现的验证证据；风险与未验证项见 [risks.md](risks.md)。

> **阶段说明**：第 1~5 节保留第一阶段与第二阶段的历史验证记录；其中 USART1 9600、393 项主机测试等为当时口径。第三阶段（2026-12-31）的编译、944 项 C 测试、静态检查与实物未验证项见[第 6 节](#6-第三阶段2026-12-31)。

## 1. 固件构建（第一/二阶段历史）

| 配置 | 结果 | Flash | RAM（含栈/堆预留） |
|---|---|---|---|
| Release (`-Os -g0`) | 成功，0 警告/错误 | 33,924 B / 65,536 B（51.76%） | 7,584 B / 20,480 B（37.03%） |
| Debug (`-O0 -g3`) | 成功，0 警告/错误 | 46,804 B / 65,536 B（71.42%） | 7,592 B / 20,480 B（37.07%） |

- 链接脚本：`_Min_Stack_Size=0x1000`（4KB）、`_Min_Heap_Size=0x400`（1KB）。
- `_printf_float` 已链接（`_dtoa_r`/`malloc` 在映射文件中出现）。
- `firmware/daolibai.hex`：95,503 B；`daolibai.bin`：33,924 B；`daolibai.elf`：289,068 B。
- 校验值见 [firmware/SHA256SUMS.txt](../firmware/SHA256SUMS.txt)。

## 2. 主机端回归测试（第一/二阶段历史）

命令与编译说明见 [tests/host/README.md](../tests/host/README.md)。

```text
Pendulum host regression tests
-------------------------------
-------------------------------
150 checks, 0 failures
```

```text
State host regression tests
---------------------------
---------------------------
243 checks, 0 failures
```

- 使用 TCC 0.9.27（x86_64）编译真实 `Pendulum.c`/`PID.c`/`State.c` 与桩 HAL；不涉及目标外设。
- 原控制测试覆盖：默认参数、启停门限、5/50ms 分频顺序、串级输出数值、目标限幅、越界/ADC 失效停机、PID 历史复位、重启无残留、int32 位置累计、每个 1ms 的 Key_Tick、PID 公式/限幅。
- State 测试覆盖：四维换算、10ms 窗口/20Hz LPF、首差分、ADC 失效、N+1 间隙阈值边界（N=1/5/9/15 与封顶）、近竖直武装、工作包络/靠轨/跳变锁存、theta 尖峰锁存、K4/`State_Reset` 停机+ADC有效+近竖直门限、theta 零点、无重复驱动读取、valid_mask/status/sample_count。共 150 + 243 = **393 项**。
- 测试桩不验证真实中断抢占、GPIO/ADC/TIM/UART/OLED 电气行为。

> 以上为第二阶段口径；第三阶段新增 `test_telemetry`（551 项），三套合计 944 项，见第 6.2 节。

## 3. 配置/生成代码核对（第一/二阶段历史）

- `.ioc` → `Core/Src/tim.c`、`adc.c`、`usart.c`、`gpio.c`、`main.c`、`main.h`、链接脚本逐项核对，详见 [hardware.md](hardware.md)。
- 确认项包括：72MHz 时钟；TIM1 PSC=71/ARR=999；TIM2 PSC=35/ARR=99/CH1 PWM；TIM3 编码器 TI12/滤波 15/IC2 反相/PSC0/ARR65535；ADC1_IN8/ADC2_IN2..5、12MHz、55.5 周期；USART1 9600 8N1、RX 上拉（第二阶段口径；第三阶段已改为 230400，见第 6 节）；K3=PA11、K4=PA12；OLED PB8/PB9 开漏初始高；LED PC13 初始高；方向脚初始低。
- 无重复 `TIM1_UP_IRQHandler` / `USART1_IRQHandler`；无重复 `MX_*_Init` / `SystemClock_Config`。
- `TIM1_UP_IRQHandler` → `HAL_TIM_IRQHandler` → `HAL_TIM_PeriodElapsedCallback` → `Pendulum_Update1ms` → `State_Update1ms`（第二阶段口径；第三阶段在末尾再调用 `Telemetry_Task1ms`，见第 6 节）；中断链内不调用 OLED/串口/printf/`HAL_Delay`/`HAL_ADC_PollForConversion`，State 也不调用 AD/Encoder 驱动。
- 5ms/50ms 分频、PID 顺序、K1/K2/K3、OLED 与原驱动未改；K4 仅在主循环收到键码 4 时调用受控 `State_Reset()`；State 的有效位/锁存只记录数据质量，不联锁控制，不自动解除锁存/启动电机。
- State 在 `STATE_TIMING_PROFILE_ENABLE=0/1` 下通过严格语法检查；其 ISR 耗时仅有静态估算（约 20–40µs），没有实物 DWT 数据。
- 编译源码中无标准外设库调用；`reference/` 独立保留，不参与构建。

## 4. CubeMX 再生成（第二阶段历史）

- 使用 STM32CubeMX 6.15.0 命令行对包含第二阶段 State 的最终 `.ioc` 重新生成；`main.c` USER CODE（含 `State.h`/`State_Init()`、K4 受控恢复、原初始化、OLED、`Fault_SafeStop`）、`stm32f1xx_it.c`、`CMakeLists.txt` 用户源与链接选项、K3/K4 标签、栈/堆配置、USART1 RX 上拉均保留。
- 最终配置副本重新生成后逐字节对比：`Core/Src/main.c`、`stm32f1xx_it.c`、`other/State/State.c/.h/State_Config.h`、`other/Timer/Timer.c`、`CMakeLists.txt`、`.ioc`、链接脚本均与仓库一致；此前生成外设文件的对比也通过。
- CubeMX CLI 的 `VP_RIF_VS_RIF1` 与无关 PDSC 版本提示在原始空工程亦出现，不影响生成；未计入编译告警。

> 第三阶段仅修改 USART1 波特率为 230400；**未执行第三阶段 CubeMX CLI 重新生成验证**，只做了 `.ioc` 与 `Core/Src/usart.c` 的文本核对（见第 6.4 节）。

## 5. 验证状态与尚未完成（第一/二阶段）

- **第一阶段**：用户已确认实物可稳定倒立，机械中值 2010；本环境未独立执行上电测试。
- **第二阶段 State**：已完成编译、393 项主机回归、静态/并发/配置审查、CubeMX 再生成保留验证；**尚未实物验证**以下项目：
  - 真实摆角比例/方向、近竖直武装、盲区浮空值、包络/跳变/尖峰锁存、K4/`State_Reset` 受控恢复实操；
  - DWT 实测 State 耗时、ISR 总时长、启用 profile 后控制时序；
  - 加 State 后闭环倒立复测、串口/OLED/长期运行/故障注入。
- 第一阶段故障路径、栈/堆高水位、看门狗、主循环刷新耗时、串口/RP 调参仍需专门测试（第三阶段串口已改为 230400 单向遥测，旧 9600 串口测试不再适用）。

请按 [hardware-test.md](hardware-test.md)、[state.md](state.md) 执行并记录；第三阶段见 [telemetry.md](telemetry.md) 第 8 节与第 6 节。

## 6. 第三阶段（2026-12-31）

> 以下为本环境实际执行的第三阶段验证。**本环境没有开发板，所有实物项均未验证**；上位机实现、CSV/线程/界面测试与限制以 [host/README.md](../host/README.md) 为准。

### 6.1 固件构建

| 配置 | 结果 | Flash | RAM（含栈/堆预留） |
|---|---|---|---|
| Release (`-Os -g0`) | 成功，0 警告/0 错误 | **35,476 B / 65,536 B（54.13%）** | **11,912 B / 20,480 B（58.16%）** |
| Debug (`-O0 -g3`) | 成功，0 警告/0 错误 | **49,388 B / 65,536 B（75.36%）** | **11,928 B / 20,480 B（58.24%）** |

- 工具：STM32CubeCLT 1.18.0（arm-none-eabi-gcc 13.3.1、CMake 3.28.1、Ninja 1.11.1）；构建产物位于 `build/Release`、`build/Debug`（`daolibai.elf/.hex/.bin/.map`）。
- 与第二阶段 Release（33,924 B Flash / 7,584 B RAM）相比，Flash +1,552 B、RAM +4,328 B，主要来自 4096 B 环形缓冲区、128 B 暂存区及遥测/诊断代码。
- 链接脚本仍为 4KB 栈 / 1KB 堆；既有 `_printf_float` 等链接选项未变；0 警告/0 错误。
- **镜像核对**：第三阶段 Release 的 `daolibai.bin` 为 35,476 B / `daolibai.hex` 99,860 B / `daolibai.elf` 290,432 B；交付前已用最终 Release 构建更新 `firmware/` 与 `SHA256SUMS.txt`（`bin` SHA-256 `E23BE2DE…32008`），详见 [firmware/README.md](../firmware/README.md)。若仍为 33,924 B，则是第二阶段镜像，**不含遥测**。

### 6.2 C 主机回归（TCC 0.9.27，桩 HAL）

| 测试 | 检查数 | 实跑结果 |
|---|---:|---|
| `tests/host/test_pendulum.c` | 150 | 0 失败 |
| `tests/host/test_state.c` | 243 | 0 失败 |
| `tests/host/test_telemetry.c`（第三阶段新增） | 551 | 0 失败 |
| **合计** | **944** | **0 失败** |

本次复核直接运行 `build/host_tests/` 下三套主机测试可执行文件，输出分别为 `150 checks, 0 failures`、`243 checks, 0 failures`、`telemetry: 551 checks, 0 failures`。`test_telemetry` 以 `TELEMETRY_TIMING_PROFILE_ENABLE=0` 编译，因此主机测试中 DWT 字段恒 0；真实 DWT 周期未读取。测试构建/覆盖细节见 [tests/host/README.md](../tests/host/README.md)。

覆盖：CRC-16/CCITT-FALSE（`"123456789" → 0x29B1`）、协议黄金帧逐字节、字段小端/容量边界、5ms 节拍与首帧 5ms、同拍状态/ADC/编码器/PWM、角度/位置环更新标志、PID 实际 PWM、保护停机事件（含非帧拍停机保留至下一帧报告一次、不重复，环满丢帧时顺延到下一成功入队帧）、ADC 失败保留原始码语义、4096B 环满整帧丢弃/高水位/回绕、32 块链式发送、HAL 忙回滚重试、外部占用 HAL 不消费数据、回调丢失自愈、诊断清零。**不覆盖**：真实 USART 电气/230400 时序、HAL IT 硬件中断行为、真实 Motor GPIO/CCR、DWT 实物读数与机械稳定性。

### 6.3 协议、黄金向量与文档

- 协议 v1 的唯一线上格式约定为 [telemetry-protocol.md](telemetry-protocol.md)：42B 帧（`AA 55` + version=1 + payload_len=32 + seq u32 LE + payload 32B + CRC16 LE），CRC-16/CCITT-FALSE 覆盖帧偏移 2..39，所有多字节量小端；字段、`pid_state`/`valid_mask`/`status` 位定义与第 8 节黄金向量均在该文档中。
- C 端 `Telemetry_EncodeFrame()` 逐字段序列化，不直接写结构体；`test_telemetry` 校验协议文档第 8 节黄金帧逐字节一致（完整帧末尾 CRC 线上为 `8E 4D`，即 `0x4D8E`）、`reserved` 强制 0、CRC 标准校验值 `0x29B1`。本次另用独立脚本复算该 42B 黄金帧：CRC 覆盖偏移 2..39 得 `0x4D8E`，`CRC("123456789")=0x29B1`，与文档和 C 测试一致。
- 本次只读核对 `other/Telemetry/Telemetry.c/.h`、`Telemetry_Config.h`、`Motor`/`Pendulum`/`Timer`/`main`/`usart`、`daolibai.ioc`、`CMakeLists.txt` 与 `tests/host/README.md`，并据此修订与第三阶段实现矛盾的旧文档（9600、默认无协议/无周期输出、`Serial_Init()` 初始化、固件无遥测等口径）。
- 文档与实现关键数值一致：230400 8N1 单向；5ms/200Hz；42B 帧；8,400 B/s 应用数据率；链路占用约 36.5%；4096B 环约 97 帧/485ms；≤128B 暂存块；DWT profile 默认开启；无下行命令。

### 6.4 静态检查

- **1ms 中断无阻塞发送**：`Telemetry.c` 中唯一的串口发送调用为 `HAL_UART_Transmit_IT(&huart1, s_txStaging, chunk)`，位于 `Telemetry_Process()`；该函数仅由主循环和 `HAL_UART_TxCpltCallback()` 调用。`Telemetry_Task1ms()` 的采集/编码/入环路径不调用 HAL UART；`Telemetry.c` 无阻塞 `HAL_UART_Transmit(` 调用（仅注释中说明不使用）；`Timer.c` 的 1ms 回调只调用 `Pendulum_Update1ms()`→`State_Update1ms()`→`Telemetry_Task1ms()`。
- **USART1 230400 一致性**：`daolibai.ioc` 中 `USART1.BaudRate=230400`、`PA9=USART1_TX`、`PA10=USART1_RX`；`Core/Src/usart.c` 中 `huart1.Init.BaudRate = 230400`，8 数据位、1 停止位、无校验、无流控、`UART_MODE_TX_RX`、16 倍过采样，PA9 复用推挽、PA10 上拉输入；二者一致。
- **初始化/中断**：`main.c` 初始化顺序为 `… → Pendulum_Init() → State_Init() → Telemetry_Init() → Timer_Init()`；主循环调用 `Telemetry_Process()`；`main.c` 不调用 `Serial_Init()`，当前活动路径不调用 `HAL_UART_Receive_IT`（仅保留模块 `Serial.c` 内定义），USART1 接收中断不启用；USART1 中断用于 TX 完成链。TIM1=0、USART1=1、SysTick=15。
- **旧 Serial 隔离**：`other/Serial` 仍在仓库与 `CMakeLists.txt` 源列表中，但未初始化；`main.c`/`Timer.c`/`Telemetry.c` 无 `Serial_*` 或阻塞发送调用路径；`Telemetry` 路径不使用 DMA。
- **协议/配置静态约束**：`Telemetry.c` 含 42B 帧长、32B 载荷、CRC 偏移 40、`sizeof(float)==4` 的编译期断言（TCC 分支跳过）；`Telemetry_Config.h` 校验帧周期、环大小、暂存块大小范围。
- **未执行**：第三阶段 CubeMX CLI 重新生成验证；`.ioc`/`usart.c` 一致性为文本核对，重新生成保留性沿用第二阶段记录。

### 6.5 Python 上位机与协议测试

- **环境**：Windows 11，Python 3.14.4；`.venv` 中 PySide6 6.12.1、pyqtgraph 0.14.0、PySerial 3.5、NumPy 2.6.0、pytest 9.2.0。
- **单元/线程测试**：`python -m pytest host/tests/test_protocol.py host/tests/test_simulator.py host/tests/test_recorder.py host/tests/test_worker.py -q` → **42 passed**，退出码 0。覆盖：
  - 协议 v1：CRC 已知值/黄金帧 42B 与文档逐字节一致、边界/随机 round-trip、保留字节/未知位、逐字节分片/粘包/噪声/截断、CRC/格式错误后重同步、序号缺口/回绕/重复/源重启、统计；
  - 模拟源经 `encode_frame` → 同一 `FrameParser`：100 帧正常流字段/范围/θ-编码器与 α-ADC 一致性、故障计数（200 帧：190 成功/CRC 6/格式 3/丢帧 10/缺口 9）、盲区窗口与恢复、故障节奏常量；
  - CSV：28 列固定表头、全部协议字段与 `reserved`、逐通道无效 `nan`、ADC 无效 `nan`、标志/重启元数据、UTF-8 无 BOM/CRLF、float32 `.9g`、流式/空导出/目录错误、记录队列满、故障流端到端；
  - Qt 线程：假串口（230400 8N1）分片读取→解析→存储→停止/关闭、零次 write、打开失败错误；仅 CRC 坏帧/噪声（无成功帧）时解析统计即时刷新；记录线程 50 帧排空写盘/统计/目录错误；导出线程异步写快照。
- **离屏真实 UI 冒烟**：`python host/tests/ui_smoke.py`（`QT_QPA_PLATFORM=offscreen`，Windows 自动设置 `QT_QPA_FONTDIR=C:\Windows\Fonts`）→ **UI SMOKE PASS**。脚本实际创建 `MainWindow`/QThreads/QTimer/PyQtGraph，验证模拟 200Hz 正常流的数值/四图+PWM、接收频率、独立线程流式记录与 CSV、断开保留会话、故障注入下 α 无效/红色 PID 告警与警告条/状态标志/CRC-格式-丢帧统计、断开后导出与 `nan` 行校验、状态图 Y 轴自动量程（合成 θ=6.67 rad、α=−1.0 rad 帧仍可见）、干净关闭；并生成 `build/host_artifacts/` 截图/CSV，`docs/images/telemetry-host-*.png` 为复制件。最近一次运行摘要：正常流 540+ 帧、记录约 150 行、故障导出约 160 行（十余行 α 无效）——具体行数随调度浮动，脚本断言不变量与下限。
- **未覆盖**：真实 STM32/USB-TTL 串口联调（假串口只验证代码路径）、原生 Windows 桌面交互/高 DPI、长时间记录、磁盘写满/休眠/USB 热插拔；离屏冒烟不替代实物验证。可视化界面已通过离屏系统字体渲染截图检查（1480×940）。
- 上位机测试/命令/CSV/线程模型/限制详见 [host/README.md](../host/README.md)；截图见 [docs/images/](../docs/images/)。

### 6.6 实物验证状态（尚未完成）

- **第一阶段**：用户已确认实物可稳定倒立，机械中值 2010；本环境未独立执行上电测试。
- **第二阶段 State**：**尚未实物验证**（比例/方向、武装/盲区/包络/跳变/尖峰、K4 恢复、DWT 等）。
- **第三阶段遥测**：**尚未实物验证**，包括：
  - USART1 230400 实际波形/波特率误差、PA9→USB-TTL RXD 帧流、PA10 不接/无下行；
  - `HAL_UART_Transmit_IT` 链式发送、TX 完成回调、HAL 忙/启动失败与回调丢失自愈的硬件行为；USB-TTL 断开重连；
  - 200Hz 连续帧流、序号连续、CRC/格式错误/丢帧为 0；OLED 主循环停顿下 4096B 环（约 485ms）高水位与丢帧；
  - `Telemetry_GetDiagnostics()` 的 DWT `task_cycles_last/max`、1ms ISR 总耗时、≥30 分钟稳定性及对原控制/OLED/按键的影响；
  - 同拍数据语义（`theta`/`alpha` 符号单位、`pwm_applied` 与 PA0/方向脚一致、保护停机位、`valid_mask/status`）与 CSV `nan` 语义的实机核对。

以上未通过前，不得把第三阶段遥测或第二阶段 State 写成“已通过”；验收步骤见 [telemetry.md](telemetry.md) 第 8 节与 [hardware-test.md](hardware-test.md) 第 7B、8 节。
