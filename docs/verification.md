# 验证记录摘要

本页只汇总可复现的验证证据；风险与未验证项见 [risks.md](risks.md)。

## 1. 固件构建

| 配置 | 结果 | Flash | RAM（含栈/堆预留） |
|---|---|---|---|
| Release (`-Os -g0`) | 成功，0 警告/错误 | 32,568 B / 65,536 B（49.69%） | 7,488 B / 20,480 B（36.56%） |
| Debug (`-O0 -g3`) | 成功，0 警告/错误 | 42,912 B / 65,536 B（65.48%） | 7,488 B / 20,480 B（36.56%） |

- 链接脚本：`_Min_Stack_Size=0x1000`（4KB）、`_Min_Heap_Size=0x400`（1KB）。
- `_printf_float` 已链接（`_dtoa_r`/`malloc` 在映射文件中出现）。
- `firmware/daolibai.hex`：91,686 B；`daolibai.bin`：32,568 B；`daolibai.elf`：283,248 B。
- 校验值见 [firmware/SHA256SUMS.txt](../firmware/SHA256SUMS.txt)。

## 2. 主机端控制逻辑回归测试

命令与编译说明见 [tests/host/README.md](../tests/host/README.md)。

```text
Pendulum host regression tests
-------------------------------
-------------------------------
150 checks, 0 failures
```

- 使用 TCC 0.9.27（x86_64）编译 `Pendulum.c` + `PID.c` 与桩 HAL；不涉及目标外设。
- 覆盖：默认参数、启停门限、5/50ms 分频顺序、串级输出数值、目标限幅、越界/ADC 失效停机、PID 历史复位、重启无残留、int32 位置累计、每个 1ms 的 Key_Tick、PID 公式/限幅。
- 测试桩不验证真实中断抢占、GPIO/ADC/TIM/UART/OLED 电气行为。

## 3. 配置/生成代码核对

- `.ioc` → `Core/Src/tim.c`、`adc.c`、`usart.c`、`gpio.c`、`main.c`、`main.h`、链接脚本逐项核对，详见 [hardware.md](hardware.md)。
- 确认项包括：72MHz 时钟；TIM1 PSC=71/ARR=999；TIM2 PSC=35/ARR=99/CH1 PWM；TIM3 编码器 TI12/滤波 15/IC2 反相/PSC0/ARR65535；ADC1_IN8/ADC2_IN2..5、12MHz、55.5 周期；USART1 9600 8N1、RX 上拉；K3=PA11、K4=PA12；OLED PB8/PB9 开漏初始高；LED PC13 初始高；方向脚初始低。
- 无重复 `TIM1_UP_IRQHandler` / `USART1_IRQHandler`；无重复 `MX_*_Init` / `SystemClock_Config`。
- `TIM1_UP_IRQHandler` → `HAL_TIM_IRQHandler` → `HAL_TIM_PeriodElapsedCallback` → `Pendulum_Update1ms`；中断链内不调用 OLED/串口/printf/`HAL_Delay`/`HAL_ADC_PollForConversion`。
- 编译源码中无标准外设库调用；`reference/` 独立保留，不参与构建。

## 4. CubeMX 再生成

- 使用 STM32CubeMX 6.15.0 命令行对最终 `.ioc` 重新生成；`main.c`/`stm32f1xx_it.c` USER CODE（含 `Fault_SafeStop`）、`CMakeLists.txt` 用户源与链接选项、K3/K4 标签、栈/堆配置、USART1 RX 上拉均保留。
- 最终配置副本重新生成后逐字节对比：`Core/Src/{tim,adc,usart,gpio,main,stm32f1xx_it}.c`、`Core/Inc/main.h`、链接脚本、`.ioc`、`CMakeLists.txt`、`other/` 与 `tests/` 用户文件全部与仓库一致。
- CubeMX CLI 的 `VP_RIF_VS_RIF1` 与无关 PDSC 版本提示在原始空工程亦出现，不影响生成；未计入编译告警。

## 5. 尚未完成

- **所有硬件/实物测试**：上电、示波器 PWM 波形、ADC 采样时序、编码器方向、电机转向、OLED/串口实际收发、闭环倒立、安全停机实测、HardFault/看门狗。
- 栈/堆高水位、CPU 负载、最坏 ADC 超时耗时、主循环刷新耗时。
- 实物机械中值与编码器方向确认。

请按 [hardware-test.md](hardware-test.md) 执行并记录。
