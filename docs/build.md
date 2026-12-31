# 编译、验证与烧录

## 1. 工具链与环境

| 工具 | 版本 |
|---|---|
| STM32CubeMX | 6.15.0 |
| STM32Cube FW_F1 | V1.8.7 |
| STM32CubeCLT | 1.18.0 |
| arm-none-eabi-gcc | 13.3.1（GNU Tools for STM32 13.3.rel1.20240926-1715） |
| CMake | 3.28.1 |
| Ninja | 1.11.1 |
| 主机回归测试编译器 | TCC 0.9.27 x86_64（仅用于主机逻辑测试，不参与固件构建） |
| 构建系统 | STM32CubeMX 生成的 CMake 工程（GCC，`-mcpu=cortex-m3 -mthumb`，newlib-nano） |

工程不依赖 Keil、FreeRTOS 或额外第三方库；除 STM32Cube HAL/CMSIS 外无外部源码依赖。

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

## 3. 最终编译结果（2026-12-31）

### Release（`-Os -g0`）

```text
Memory region         Used Size  Region Size  %age Used
             RAM:        7584 B        20 KB     37.03%
           FLASH:       33924 B        64 KB     51.76%

Linking C executable daolibai.elf
```

- 构建状态：**成功，0 警告、0 错误**（42 个编译/链接步骤 clean build，含第二阶段 State）。
- RAM 7,584 B 包含栈预留 4,096 B + 堆预留 1,024 B；Flash 33,924 B / 65,536 B。
- 镜像大小：`daolibai.bin` 33,924 B；`daolibai.hex` 95,503 B；`daolibai.elf` 289,068 B。
- `build/Release/daolibai.map` 确认 `_Min_Stack_Size = 0x1000`、`_Min_Heap_Size = 0x400`。
- 与第一阶段（State 加入前）相比：Flash +1,356 B，RAM +96 B；State.o `text=1,476 B`，其中 `State_Update1ms` 为 `0x3B8 B`、约 312 条静态指令。State 的额外中断耗时约 20–40µs 为静态估算，需 DWT 实测。

### Debug（`-O0 -g3`）

```text
Memory region         Used Size  Region Size  %age Used
             RAM:        7592 B        20 KB     37.07%
           FLASH:       46804 B        64 KB     71.42%
```

- 构建状态：**成功，0 警告、0 错误**。

### 为什么提高栈/堆

- 原始 OLED 驱动使用 `vsprintf` 显示 `%f`。HAL 工程采用 newlib-nano，必须链接 `_printf_float`（CMake 中 `-Wl,-u,_printf_float`），否则 `%f` 显示异常。
- `_printf_float` → `_dtoa_r` 会调用 `malloc`（映射文件可见），因此将堆从默认 512 B 提至 **1,024 B**；同时 `OLED_Printf` 有 256 B 局部格式缓冲，栈从 1 KB 提至 **4 KB**。
- 具体高水位未在开发板上测量，见 [risks.md](risks.md)。 
- `OLED_Data.c` 保留江协原始字模的大括号初始化写法，仅对该源文件加 `-Wno-missing-braces`，不修改字模数据；因此最终构建无警告。

### 关键链接符号检查

`arm-none-eabi-nm` 验证：

- `TIM1_UP_IRQHandler`、`USART1_IRQHandler` 各只有一份定义（`Core/Src/stm32f1xx_it.c`）；
- `HAL_TIM_PeriodElapsedCallback`、`Pendulum_Update1ms`、`State_Update1ms`、`Fault_SafeStop` 存在；
- `__io_putchar` 为强符号，`_write` 为 `syscalls.c` 的弱符号；
- `_printf_float` 已链接，`_dtoa_r`/`malloc` 被包含；映射无 `_write`/`fputc` 重复定义。

## 4. CubeMX 可重复生成验证

- 使用 **STM32CubeMX 6.15.0 命令行模式**（`config load` → `project generate` → `exit`）对最终 `.ioc` 重新生成。
- 验证结果：
  - `Core/Src/main.c` 的 USER CODE（初始化顺序、K1/K2/K3、OLED 显示、Error_Handler 停机、`State.h` 与 `State_Init()`）保留；
  - `Core/Src/stm32f1xx_it.c` 的 USER CODE（`FaultStop.h` 与 5 处 `Fault_SafeStop()`）保留；
  - `CMakeLists.txt` 中的用户源文件、`-Wl,-u,_printf_float` 与 HEX/BIN 后处理保留；
  - 标签保持 K3=PA11、K4=PA12；栈/堆保持 0x1000/0x400；USART1 RX 保持上拉；
  - 对包含第二阶段 State 的最终配置副本重新生成后逐字节对比：`Core/Src/main.c`、`other/State/*`、`other/Timer/Timer.c`、`CMakeLists.txt`、`.ioc`、链接脚本等用户/生成文件均与仓库一致；State 接入不会被 CubeMX 覆盖。
- CubeMX CLI 会输出 `VP_RIF_VS_RIF1 cannot be retrieved for this MCU`（原空工程亦复现）及与本工程无关的 PDSC 版本告警；不影响生成结果，也不是编译警告。

## 5. 主机端回归测试

测试源码与说明：[tests/host/](../tests/host/README.md)。使用桩 HAL 编译真实 `Pendulum.c`/`PID.c`/`State.c`，不依赖目标板：

- 编译器：TCC 0.9.27 x86_64（Windows）
- 结果：`test_pendulum` **150 checks, 0 failures**；`test_state` **243 checks, 0 failures**；合计 **393 项，0 失败**，退出码 0。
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
  - 编码器尖峰锁存与 State_Reset 后重建、theta 零点标定、State 不重复调用 AD/Encoder、sample_count/valid_mask/status。
  - K4/`State_Reset()` 受控恢复门限：PID 运行中拒绝、摆杆非竖直拒绝、ADC 失效拒绝；PID 停止+ADC 有效+近竖直才返回 true；成功时不清除 PID 状态、不启动电机/不亮 LED，下一拍重新武装；`State_Reset` 失败时锁存保持不变。
- 局限：不模拟真实中断抢占，不验证 GPIO/ADC/TIM/UART/OLED 硬件与电气特性，不能替代 [实物测试](hardware-test.md)。

## 6. 静态/配置检查结果

- `.ioc` → `Core/Src/tim.c/adc.c/usart.c/gpio.c/main.c` → 链接脚本逐项核对一致（详见 [hardware.md](hardware.md)）。
- 工程编译源码中无标准外设库文件/调用；`reference/` 仅作为参考保留，不参与构建。
- 无重复 `MX_*_Init`、`SystemClock_Config`、`TIM1_UP_IRQHandler`、`USART1_IRQHandler`。
- TIM1 ISR 调用链中无 OLED、串口发送、`HAL_Delay`、`printf`、`HAL_ADC_PollForConversion`。
- `AD_GetValueChecked` 使用固定 1000 次 EOC 轮询；`_printf_float` 已链接；`_Min_Stack_Size`/`_Min_Heap_Size` 已生效。
- 控制模块（`Pendulum.c`、`AD.c`、`Encoder.c`、`PID.c`、`Timer.c`）及 `State.c` 以 `-Wall -Wextra -Wshadow -Wconversion -Wsign-conversion` 等严格选项做语法检查：0 警告；`main.c` 仅变量参数 `%f` 导致的 float→double 提升提示（C 变参正常行为，默认构建不启用该额外告警）。
- `State.c` 在 `STATE_TIMING_PROFILE_ENABLE=0/1` 两种配置下均通过严格语法检查；另用临时副本将 profile 置 1 完成整工程 Release 构建：0 警告。DWT 实际周期数仍需在实物读取。State 不调用 ADC/编码器驱动（主机测试断言），ISR 路径无 HAL 阻塞、无 OLED/串口/动态内存。

## 7. 固件镜像与烧录

[firmware/](../firmware) 包含本次最终 Release 镜像与 `SHA256SUMS.txt`：

| 文件 | 大小（B） | 说明 |
|---|---|---|
| `daolibai.hex` | 95,503 | Intel HEX，可直接烧录（基址 0x08000000） |
| `daolibai.bin` | 33,924 | 原始二进制，烧录地址 0x08000000 |
| `daolibai.elf` | 289,068 | 带符号/调试信息，可配合 ST-Link/GDB |
| `SHA256SUMS.txt` | — | 三者的 SHA-256 |

烧录示例（ST-Link + STM32CubeProgrammer）：

```powershell
STM32_Programmer_CLI.exe -c port=SWD -w firmware\daolibai.hex -v -rst
```

> 也可使用 STM32CubeIDE / CubeProgrammer GUI。烧录前确认 SWD 接线（PA13/PA14、GND、3.3V）和供电正确，首次上电建议限流并脱开机械负载。

## 8. 验证边界

本次已完成：第一阶段 HAL 工程编译/配置核对/主机逻辑回归/CubeMX 再生成验证；用户已确认第一阶段实物可稳定倒立（`CENTER_ANGLE=2010`）；第二阶段 State 编译、393 项主机回归、静态/配置/临界区审查、CubeMX 再生成保留 State 接入验证；第二轮修复（ADC 缺失 N+1 阈值、K4 受控恢复门限）已重新编译/测试。

**未完成：第二阶段 State 的实物验证**，包括：
- 真实摆杆角度比例/方向、近竖直武装、盲区浮空值、包络/跳变/尖峰锁存、K4/`State_Reset` 受控恢复实物复核；
- DWT 实测 State 耗时、启用 profile 后控制时序、1ms ISR 总时长；
- 上板闭环倒立复测（确认新增 State 计算不影响原稳定控制）、串口/OLED/长期运行与故障注入。

第一阶段部分故障路径（ADC 超时注入、栈高水位、HardFault、看门狗）及串口/RP 调参仍未专门验证。步骤与通过标准见 [hardware-test.md](hardware-test.md)、[state.md](state.md)，风险见 [risks.md](risks.md)。
