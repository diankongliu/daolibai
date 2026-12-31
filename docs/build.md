# 编译、验证与烧录

## 1. 工具链与环境

| 工具 | 版本 |
|---|---|
| STM32CubeMX | 6.15.0（第二阶段的 `.ioc` 再生成验证使用；第三阶段未重跑 CLI） |
| STM32Cube FW_F1 | V1.8.7 |
| STM32CubeCLT | 1.18.0 |
| arm-none-eabi-gcc | 13.3.1（GNU Tools for STM32 13.3.rel1.20240926-1715） |
| CMake | 3.28.1 |
| Ninja | 1.11.1 |
| 主机 C 回归编译器 | TCC 0.9.27 x86_64（仅用于主机逻辑测试，不参与固件构建） |
| 上位机运行环境 | Python 3.14.4（Windows）；PySide6 6.12.1、pyqtgraph 0.14.0、PySerial 3.5、NumPy 2.6.0 |
| 上位机测试 | pytest 9.2.0；离屏 Qt UI 冒烟脚本 |

固件不依赖 Keil、FreeRTOS 或额外第三方库；除 STM32Cube HAL/CMSIS 外无外部源码依赖。
上位机依赖与启动见 [host/README.md](../host/README.md)。

## 2. 构建命令

在仓库根目录执行（PowerShell 示例，按本机 CubeCLT 安装位置调整 PATH）：

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.18.0\Ninja\bin;C:\ST\STM32CubeCLT_1.18.0\CMake\bin;" + $env:Path

cmake --preset Release
cmake --build --preset Release --clean-first
```

Debug 构建：

```powershell
cmake --preset Debug
cmake --build --preset Debug --clean-first
```

输出位于 `build/Release/` 或 `build/Debug/`：`daolibai.elf`、`daolibai.hex`、`daolibai.bin`、`daolibai.map`（HEX/BIN 由 CMake 的 POST_BUILD 命令调用 `arm-none-eabi-objcopy` 生成）。

## 3. 最终编译结果（第三阶段，2026-12-31）

### Release（`-Os -g0`）

```text
Memory region         Used Size  Region Size  %age Used
             RAM:       11912 B        20 KB     58.16%
           FLASH:       35476 B        64 KB     54.13%
```

- 构建状态：**成功，0 警告、0 错误**（43 个编译/链接步骤 clean build；完整日志检索无 `warning:`/`error:`）。
- RAM 11,912 B 包含栈预留 4,096 B + 堆预留 1,024 B；Flash 35,476 B / 65,536 B。
- 镜像大小：`daolibai.bin` 35,476 B；`daolibai.hex` 99,860 B；`daolibai.elf` 290,432 B。
- `build/Release/daolibai.map` 确认 `_Min_Stack_Size = 0x1000`、`_Min_Heap_Size = 0x400`。
- 与第二阶段 Release（Flash 33,924 B / RAM 7,584 B）相比：Flash **+1,552 B**，RAM **+4,328 B**。RAM 增量主要来自 `Telemetry` 的 4096 B 环形缓冲区、128 B 发送暂存区与诊断/会话状态；Flash 增量来自遥测编码/CRC、Motor 实际 PWM 记录、控制快照标志与 UART TX 回调。新增栈帧（局部 42B 帧与快照）包含在 4KB 栈余量内，但真实高水位待上板测量。

### Debug（`-O0 -g3`）

```text
Memory region         Used Size  Region Size  %age Used
             RAM:       11928 B        20 KB     58.24%
           FLASH:       49388 B        64 KB     75.36%
```

- 构建状态：**成功，0 警告、0 错误**（clean build 日志检索无 `warning:`/`error:`）。

### 为什么提高栈/堆

- 原始 OLED 驱动使用 `vsprintf` 显示 `%f`。HAL 工程采用 newlib-nano，必须链接 `_printf_float`（CMake 中 `-Wl,-u,_printf_float`），否则 `%f` 显示异常。
- `_printf_float` → `_dtoa_r` 会调用 `malloc`（映射文件可见），因此将堆从默认 512 B 提至 **1,024 B**；同时 `OLED_Printf` 有 256 B 局部格式缓冲，栈从 1 KB 提至 **4 KB**。
- 具体栈/堆高水位未在开发板上测量，见 [risks.md](risks.md)。
- `OLED_Data.c` 保留江协原始字模的大括号初始化写法，仅对该源文件加 `-Wno-missing-braces`，不修改字模数据；因此构建无警告。

### 关键链接符号检查

`arm-none-eabi-nm`/`arm-none-eabi-size` 验证（Release）：

- `TIM1_UP_IRQHandler`、`USART1_IRQHandler` 各只有一份定义（`Core/Src/stm32f1xx_it.c`）；
- `HAL_TIM_PeriodElapsedCallback`、`Pendulum_Update1ms`、`State_Update1ms`、`Telemetry_Task1ms`、`Fault_SafeStop` 存在；
- 遥测符号：`Telemetry_Init`、`Telemetry_Task1ms`、`Telemetry_Process`、`Telemetry_EncodeFrame`（`-Os` 下为 `.part.0`）、`Telemetry_Crc16`、`HAL_UART_TxCpltCallback`、`Motor_GetAppliedPWM`；
- `__io_putchar` 为强符号，`_write` 为 `syscalls.c` 的弱符号；`_printf_float` 已链接，`_dtoa_r`/`malloc` 被包含；无重复 `_write`/`fputc`。
- 旧 `Serial` 的阻塞发送符号仍存在于 ELF（模块保留），但 `main.c` 不再调用 `Serial_Init()`，遥测路径不调用 `Serial_Send*`/`printf`。

## 4. CubeMX 可重复生成说明

- **第二阶段**曾使用 STM32CubeMX 6.15.0 命令行模式对当时 `.ioc` 重新生成并逐字节验证：`main.c` USER CODE、`stm32f1xx_it.c` USER CODE、`CMakeLists.txt` 用户源/链接选项、标签、栈/堆配置保持；生成文件与仓库一致。
- **第三阶段**在本环境**没有执行** CubeMX CLI 重新生成（仅完成 `.ioc` → `usart.c`/`main.c`/`timer`/CMake 的文本一致性核对）：
  - `daolibai.ioc`：`USART1.BaudRate=230400`（其余 USART 参数未变）、TIM/ADC/NVIC/引脚未变；
  - `Core/Src/usart.c`：`huart1.Init.BaudRate = 230400;` 与 `.ioc` 一致；
  - 用户文件（`other/Telemetry/*`、`other/Motor`、`other/Pendulum`、`other/Timer`、`other/Serial`、`main.c` USER CODE、`CMakeLists.txt` 用户源）都在 CubeMX 保留区域/用户文件中。
- 仍建议在下次用 CubeMX 打开/生成时核对：`main.c` 的 USER CODE（`Telemetry.h`、`Telemetry_Init()`、`Telemetry_Process()`、无 `Serial_Init()`）、`stm32f1xx_it.c` 的 `Fault_SafeStop`、`CMakeLists.txt` 用户源（含 `other/Telemetry/Telemetry.c`）、USART1 波特率保持 230400、K3=PA11/K4=PA12、栈/堆 0x1000/0x400、USART1 RX 上拉保留。第三阶段未声称已通过再生成验证，见 [risks.md](risks.md)。
- 已知 CubeMX CLI 输出 `VP_RIF_VS_RIF1 cannot be retrieved for this MCU`（原空工程亦复现）及与本工程无关的 PDSC 告警；不是编译警告。

## 5. 主机端回归测试

测试源码与说明：[tests/host/](../tests/host/README.md)。主机 C 测试使用桩 HAL/Motor/UART IT 编译真实 `Pendulum.c`/`PID.c`/`State.c`/`Telemetry.c`，不依赖目标板：

- 编译器：TCC 0.9.27 x86_64（Windows）
- 结果：`test_pendulum` **150 checks, 0 failures**；`test_state` **243 checks, 0 failures**；`test_telemetry` **551 checks, 0 failures**；合计 **944 项，0 失败**，退出码 0。
- `test_pendulum` 覆盖：
  - 默认参数（0.28/0.01/0.36、0.4/0/4、2010、0/±100）与上电停止；
  - 启动门限（ADC 未就绪、采样无效、1510/2510 边界及外侧拒绝，1511..2509 允许）；
  - 5ms/50ms 周期，第 50ms 内环先执行、外环后执行；
  - 串级数值手算：位置误差 408 → Out 限幅 +100 → 角度目标 1910 → 第 55ms 角度 Out -65、第 60ms -30；
  - 目标 ±408 步进及 ±4080 限幅；
  - 超限停机/ADC 失效停机，PID ErrorInt/Error0/Error1/Out 复位；
  - 重启后第 5/50/55ms 输出与首次启动一致，无旧积分/微分残留；
  - 位置累计 int32（3×30000=90000）；每 1ms 调用一次 Key_Tick；
  - `PID_Update` 与 `PID_Reset` 的公式数值、Ki=0 清积分、输出限幅。
- `test_state` 覆盖：
  - theta/alpha 单位换算、默认 408 counts/rev 与 704.6 counts/rad、theta 连续/可选 wrap；
  - theta_dot 10ms 窗口（前 9 拍无效、第 10 拍有效、与 LPF 对照）及 alpha_dot 首差分/LPF 数值；
  - ADC 采样失败/恢复、跨间隙大跳变、5 拍间隙阈值缩放；
  - ADC 连续缺失 N 拍 → 实际间隔 N+1 周期的阈值边界：N=1/5/9/15，140/141、422/423、704/705 码；含 10 拍封顶验证；
  - 近竖直武装窗口（盲区典型浮空值 1883 不直接有效）、靠轨锁存、工作包络（50 码/拍缓慢越界）、摆角跳变锁存、锁存后回中值仍无效；
  - 编码器尖峰锁存与 State_Reset 后重建、theta 零点标定、State 不重复调用 AD/Encoder、sample_count/valid_mask/status；
  - K4/`State_Reset()` 受控恢复门限：PID 运行中拒绝、摆杆非竖直拒绝、ADC 失效拒绝；PID 停止+ADC 有效+近竖直才返回 true；成功时不清除 PID 状态、不启动电机/不亮 LED，下一拍重新武装；`State_Reset` 失败时锁存保持不变。
- `test_telemetry`（第三阶段，551 项）覆盖：
  - CRC 标准值 `0x29B1`、文档 42B 黄金向量逐字节、字段小端/类型、边界与空指针；不发送结构体填充；
- 5ms 周期与首帧 5ms、序号/时间戳、同拍快照（四维状态/原始 ADC/编码器累计/实际 PWM）、角度环/位置环更新标志、帧拍与非帧拍保护停机事件（报告一次/不重复，携带事件的帧因环满被丢时顺延到下一成功帧）、ADC 失败原始码语义；
  - 环形缓冲区满整帧丢弃（100 帧→入队 97、丢 3、高水位 4074B）、回绕、32 块链式发送、HAL_BUSY 回滚重试、外部占用 HAL 不消费数据、完成回调丢失自愈、诊断与重新 Init 清空；
  - 与真实 `Pendulum.c`/`State.c` 集成，验证实际 PWM 由控制层更新后在同一拍被遥测捕获（如启动后第 10ms `pwm_applied=-26`、第 55ms 位置环更新与 `-15`）。
- 局限：不模拟真实中断抢占，不验证 GPIO/ADC/TIM/UART/OLED 硬件与电气特性、真实 UART IT 链、DWT 耗时，不能替代 [实物测试](hardware-test.md)。

## 6. 上位机测试与界面验证

- 依赖安装：`python -m venv .venv` + `pip install -r host/requirements.txt`（测试另需 `requirements-dev.txt`）。
- pytest：`test_protocol.py` + `test_simulator.py` + `test_recorder.py` + `test_worker.py` 共 **42 passed**（2026-12-31，Windows 11 / Python 3.14.4）。
- 离屏 UI 冒烟：`python host/tests/ui_smoke.py` → **UI SMOKE PASS**；覆盖正常模拟源、四维/PWM 波形、接收频率、流式记录（独立线程）→ 停止 → CSV 校验、断开保留会话、故障注入（CRC/格式/丢帧 + α 无效显示）、断开后导出与 `nan` 校验、干净关闭；生成 `build/host_artifacts/` 截图/CSV，`docs/images/` 中截图由其复制。
- 覆盖点、命令、CSV 列、线程模型与限制详见 [host/README.md](../host/README.md)。无真实 USB-TTL/STM32 联调；假串口测试只验证代码路径，不能替代真实串口电气/驱动验证。
- 上位机不向 MCU 写入任何字节（代码无 `ser.write`；假串口桩若被写会直接失败）。

## 7. 静态/配置检查结果

- `.ioc` → `Core/Src/usart.c` 波特率一致（230400）；TIM1 PSC=71/ARR=999（1ms）、TIM2 20kHz、TIM3 编码器、ADC 配置未变。
- 工程编译源码中无标准外设库文件/调用；`reference/` 仅作为参考保留，不参与构建。
- 无重复 `MX_*_Init`、`SystemClock_Config`、`TIM1_UP_IRQHandler`、`USART1_IRQHandler`；`HAL_UART_TxCpltCallback` 仅由 `Telemetry.c` 定义。
- TIM1 ISR 调用链：`HAL_TIM_PeriodElapsedCallback` → `Pendulum_Update1ms` → `State_Update1ms` → `Telemetry_Task1ms`；其中无 OLED、无 `HAL_UART_Transmit*`/`Serial_*`/`printf`、无 `HAL_Delay`、无 `HAL_ADC_PollForConversion`、无动态内存；遥测只做快照/编码/CRC/入环。
- 唯一串口发送调用位于 `Telemetry_Process()` 内：`HAL_UART_Transmit_IT()`（非阻塞）；无 `HAL_UART_Transmit()`/`HAL_UART_Transmit_DMA()` 调用。
- `main.c` 不再调用 `Serial_Init()`；USART1 接收中断未 arm（无 RXNEIE/PEIE/EIE），无任何下行命令处理；PA10 仅保留上拉输入硬件配置。
- 旧 `Serial.c` 仍定义 `HAL_UART_RxCpltCallback`/`HAL_UART_ErrorCallback`；在未启用接收/错误中断的当前路径不会触发，其阻塞发送不得与遥测混用（见 [risks.md](risks.md) R34）。
- `AD_GetValueChecked` 仍用固定 1000 次 EOC 轮询；`_printf_float` 已链接；`_Min_Stack_Size`/`_Min_Heap_Size` 已生效。
- 新增模块（`Telemetry.c`、`Pendulum.c`、`Motor.c`）经 `-Wall -Wextra -Wshadow -Wconversion -Wsign-conversion` 严格语法检查：0 警告；`Telemetry.c` 在 Release/Debug 构建下默认开启 DWT profile，编译通过。
- 遥测环容量/帧长/配置在编译期检查（`Telemetry_Config.h`、`Telemetry.c`）；协议/帧长/浮点大小有 `_Static_assert`（GCC）。DWT 实际周期数仍需实物读取。

## 8. 固件镜像与烧录

[firmware/](../firmware) 包含第三阶段最终 Release 镜像与 `SHA256SUMS.txt`：

| 文件 | 大小（B） | 说明 |
|---|---:|---|
| `daolibai.hex` | 99,860 | Intel HEX，可直接烧录（基址 0x08000000） |
| `daolibai.bin` | 35,476 | 原始二进制，烧录地址 0x08000000 |
| `daolibai.elf` | 290,432 | 带符号/调试信息，可配合 ST-Link/GDB |
| `SHA256SUMS.txt` | — | 三者的 SHA-256 |

```text
E23BE2DEC125ED8EB2ABC2F7257A71F8BF5A7C6FA455D5EB1010C883DE432008  daolibai.bin
0502B91F36F62249112543F717711212D542508B6450A6E64970A24C01BFD2F4  daolibai.elf
36E8C7CD14C912D7EC6B9F55CA95EA593CE1445F17CA3762F782142519BC3841  daolibai.hex
```

烧录示例（ST-Link + STM32CubeProgrammer）：

```powershell
STM32_Programmer_CLI.exe -c port=SWD -w firmware\daolibai.hex -v -rst
```

> 也可使用 STM32CubeIDE / CubeProgrammer GUI。烧录前确认 SWD 接线（PA13/PA14、GND、3.3V）和供电正确，首次上电建议限流并脱开机械负载；核对镜像大小/哈希，避免误烧旧阶段镜像。详见 [firmware/README.md](../firmware/README.md)。

## 9. 验证边界

**已完成（本环境）**：
- 第一阶段：HAL 工程编译/配置核对/主机逻辑回归/CubeMX 再生成验证；用户已确认第一阶段实物可稳定倒立（`CENTER_ANGLE=2010`）。
- 第二阶段：State 编译、243 项主机回归、静态/配置/临界区审查、CubeMX 再生成保留 State 接入验证；两轮修复（ADC 缺失 N+1 阈值、K4 受控恢复门限）重新编译/测试。
- 第三阶段：`other/Telemetry` 实现与 Release/Debug 编译（0 警告）；`test_telemetry` 551 项 + 原 393 项共 944 项 C 回归；Python 42 项单元/线程测试与离屏 UI 冒烟通过；协议/重同步/CSV/记录线程/模拟源/界面截图验证；文档与镜像更新。

**未完成（必须上板/后续审查）**：
- 第二阶段 State 的实物验证：真实摆杆角度比例/方向、近竖直武装、盲区浮空值、包络/跳变/尖峰锁存、K4 受控恢复；DWT 实测 State 耗时；启用后闭环倒立复测、串口/OLED/长期运行与故障注入。
- 第三阶段遥测实物验证：USART1 230400 波形/帧率、HAL UART IT 链式续发与完成回调、200Hz 连续接收、DWT `task_cycles_last/max`、`frames_dropped`/环高水位、OLED 主循环停顿下的缓冲余量、USB-TTL 断开/重连、长时间（≥30 分钟）稳定性、真实串口与上位机联调、记录/导出实机数据。
- 第三阶段 CubeMX CLI 重新生成未执行；仅文本一致性核对。
- 第一阶段部分故障路径（ADC 超时注入、栈高水位、HardFault、看门狗）及旧串口/RP 调参仍未专门验证；看门狗当前未启用。

具体步骤与通过标准见 [hardware-test.md](hardware-test.md)、[state.md](state.md)、[telemetry.md](telemetry.md) 第 8 节；风险见 [risks.md](risks.md)；上位机操作见 [host/README.md](../host/README.md)。
