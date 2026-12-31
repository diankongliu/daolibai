# 验证记录摘要

本页只汇总可复现的验证证据；风险与未验证项见 [risks.md](risks.md)。

## 1. 固件构建

| 配置 | 结果 | Flash | RAM（含栈/堆预留） |
|---|---|---|---|
| Release (`-Os -g0`) | 成功，0 警告/错误 | 33,924 B / 65,536 B（51.76%） | 7,584 B / 20,480 B（37.03%） |
| Debug (`-O0 -g3`) | 成功，0 警告/错误 | 46,804 B / 65,536 B（71.42%） | 7,592 B / 20,480 B（37.07%） |

- 链接脚本：`_Min_Stack_Size=0x1000`（4KB）、`_Min_Heap_Size=0x400`（1KB）。
- `_printf_float` 已链接（`_dtoa_r`/`malloc` 在映射文件中出现）。
- `firmware/daolibai.hex`：95,503 B；`daolibai.bin`：33,924 B；`daolibai.elf`：289,068 B。
- 校验值见 [firmware/SHA256SUMS.txt](../firmware/SHA256SUMS.txt)。

## 2. 主机端回归测试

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

## 3. 配置/生成代码核对

- `.ioc` → `Core/Src/tim.c`、`adc.c`、`usart.c`、`gpio.c`、`main.c`、`main.h`、链接脚本逐项核对，详见 [hardware.md](hardware.md)。
- 确认项包括：72MHz 时钟；TIM1 PSC=71/ARR=999；TIM2 PSC=35/ARR=99/CH1 PWM；TIM3 编码器 TI12/滤波 15/IC2 反相/PSC0/ARR65535；ADC1_IN8/ADC2_IN2..5、12MHz、55.5 周期；USART1 9600 8N1、RX 上拉；K3=PA11、K4=PA12；OLED PB8/PB9 开漏初始高；LED PC13 初始高；方向脚初始低。
- 无重复 `TIM1_UP_IRQHandler` / `USART1_IRQHandler`；无重复 `MX_*_Init` / `SystemClock_Config`。
- `TIM1_UP_IRQHandler` → `HAL_TIM_IRQHandler` → `HAL_TIM_PeriodElapsedCallback` → `Pendulum_Update1ms` → `State_Update1ms`；中断链内不调用 OLED/串口/printf/`HAL_Delay`/`HAL_ADC_PollForConversion`，State 也不调用 AD/Encoder 驱动。
- 5ms/50ms 分频、PID 顺序、K1/K2/K3、OLED 与原驱动未改；K4 仅在主循环收到键码 4 时调用受控 `State_Reset()`；State 的有效位/锁存只记录数据质量，不联锁控制，不自动解除锁存/启动电机。
- State 在 `STATE_TIMING_PROFILE_ENABLE=0/1` 下通过严格语法检查；其 ISR 耗时仅有静态估算（约 20–40µs），没有实物 DWT 数据。
- 编译源码中无标准外设库调用；`reference/` 独立保留，不参与构建。

## 4. CubeMX 再生成

- 使用 STM32CubeMX 6.15.0 命令行对包含第二阶段 State 的最终 `.ioc` 重新生成；`main.c` USER CODE（含 `State.h`/`State_Init()`、K4 受控恢复、原初始化、OLED、`Fault_SafeStop`）、`stm32f1xx_it.c`、`CMakeLists.txt` 用户源与链接选项、K3/K4 标签、栈/堆配置、USART1 RX 上拉均保留。
- 最终配置副本重新生成后逐字节对比：`Core/Src/main.c`、`stm32f1xx_it.c`、`other/State/State.c/.h/State_Config.h`、`other/Timer/Timer.c`、`CMakeLists.txt`、`.ioc`、链接脚本均与仓库一致；此前生成外设文件的对比也通过。
- CubeMX CLI 的 `VP_RIF_VS_RIF1` 与无关 PDSC 版本提示在原始空工程亦出现，不影响生成；未计入编译告警。

## 5. 验证状态与尚未完成

- **第一阶段**：用户已确认实物可稳定倒立，机械中值 2010；本环境未独立执行上电测试。
- **第二阶段 State**：已完成编译、393 项主机回归、静态/并发/配置审查、CubeMX 再生成保留验证；**尚未实物验证**以下项目：
  - 真实摆角比例/方向、近竖直武装、盲区浮空值、包络/跳变/尖峰锁存、K4/`State_Reset` 受控恢复实操；
  - DWT 实测 State 耗时、ISR 总时长、启用 profile 后控制时序；
  - 加 State 后闭环倒立复测、串口/OLED/长期运行/故障注入。
- 第一阶段故障路径、栈/堆高水位、看门狗、主循环刷新耗时、串口/RP 调参仍需专门测试。

请按 [hardware-test.md](hardware-test.md)、[state.md](state.md) 执行并记录。
