# 外设配置与引脚分配

本文记录本移植工程实际生成并编译的硬件配置。配置源为 [daolibai.ioc](../daolibai.ioc)，生成代码位于 `Core/Src`、`Core/Inc`，时钟与引脚均可由 CubeMX 重新生成。

> **第三阶段更新（当前）**：在既有控制与 `State` 之上新增 `other/Telemetry` 与只读上位机；USART1 由 `9600 8N1` 改为 **230400 8N1 单向遥测发送**（PA9=TX；PA10=RX 引脚保留上拉但不使用；不启用接收中断、不解析下行命令；无远程启动/调参）。`main.c` 不再调用 `Serial_Init()`，旧 `Serial` 保留但不启用。PID 参数/算法/安全保护、1ms/5ms/50ms 控制周期和 OLED 均未改。协议与验证状态见 [telemetry-protocol.md](telemetry-protocol.md)、[telemetry.md](telemetry.md)。
>
> **第二阶段（历史）**：`State` 状态采集未新增任何外设或引脚，只复用 TIM1 1ms 节拍、ADC1_IN8（摆杆角度）与 TIM3（横杆编码器）经 Pendulum 汇总的数据；当时 `.ioc` 无变化。第三阶段外设层面仅变更 USART1 波特率（见下文）。

## 1. 主控与时钟

- MCU：STM32F103C8T6（LQFP48，64KB Flash / 20KB RAM）。
- HSE：外部 8MHz 晶振（PD0/PD1）。
- PLL：HSE × 9 = **72MHz**；SYSCLK/HCLK = 72MHz，AHB 分频 1。
- APB1：HCLK/2 = 36MHz；APB1 定时器时钟因预分频 ≠1 而 ×2 = **72MHz**。
- APB2：HCLK/1 = 72MHz；APB2 定时器时钟 = **72MHz**。
- ADC 时钟：PCLK2/6 = **12MHz**（`RCC.ADCPresc=RCC_ADCPCLK2_DIV6`，`RCC.ADCFreqValue=12000000`）。
- Flash 等待周期：2（`FLASH_LATENCY_2`）。
- 原工程使用 HSE×9 的 72MHz 配置；现有 CubeMX 空工程的 RCC/SYS 设置被保留并扩展，未更改系统主频。

`Core/Src/main.c` 中 `SystemClock_Config()` 的顺序：HSE + PLL ×9 → AHB/APB 分频 → `HAL_RCCEx_PeriphCLKConfig()` 设置 ADC 分频为 6。生成结果已核对。

## 2. 外设与引脚总表

| 功能 | 外设 / 信号 | 引脚 | 实际配置 | 备注 |
|---|---|---|---|---|
| 电机 PWM | TIM2_CH1 | PA0 | 复用推挽；TIM2 内部时钟；PSC=35、ARR=99；PWM 模式 1、高极性；初始 CCR1=0；20kHz | 72MHz/(35+1)/(99+1)=20kHz；`Motor_Init()` 启动 |
| 电机方向 AIN1 | GPIO 输出 | PB12 | 推挽输出、高速、无上下拉，初始低 | 正转：AIN1=0、AIN2=1 |
| 电机方向 AIN2 | GPIO 输出 | PB13 | 推挽输出、高速、无上下拉，初始低 | 反转：AIN1=1、AIN2=0 |
| 电机编码器 | TIM3_CH1/CH2 | PA6 / PA7 | 编码器接口 TI12；PSC=0、ARR=65535；IC1 滤波 15/不反相；IC2 滤波 15/反相；上拉输入 | 保留原始计数极性；`HAL_TIM_Encoder_Start` 在 `Encoder_Init()` |
| 摆杆角度 | ADC1_IN8 | PB0 | 模拟输入；单次转换、软件触发、右对齐、Rank1、采样 55.5 周期；ADC1 独立模式 | 约 5.67µs/次；`AD_Init()` 校准并试采 |
| 电位器 RP1 | ADC2_IN2 | PA2 | 模拟输入；ADC2 单次、软件触发、右对齐、Rank1、55.5 周期 | 默认不参与调参；`RP_GetValue` 每次切通道 |
| 电位器 RP2 | ADC2_IN3 | PA3 | 同上 | 同上 |
| 电位器 RP3 | ADC2_IN4 | PA4 | 同上 | 同上 |
| 电位器 RP4 | ADC2_IN5 | PA5 | 同上 | 同上 |
| 1ms 定时中断 | TIM1_UP | 无外部引脚 | 内部时钟；PSC=71、ARR=999；更新中断使能；抢占优先级 0 | 72MHz/72/1000=1kHz；`Timer_Init()` 启动；回调顺序 Pendulum → State → Telemetry（遥测只入队内存） |
| 串口 TX | USART1_TX | PA9 | 复用推挽、高速；**230400 8N1、无流控** | 第三阶段由 `Telemetry` 以 `HAL_UART_Transmit_IT()` 非阻塞发送；不再由 `Serial_Init()` 启动 |
| 串口 RX | USART1_RX | PA10 | 上拉输入（保留原始 `GPIO_Mode_IPU` 语义）；USART1 全局中断 | RX 引脚保留上拉但**不使用**；不启动接收、不解析下行命令；USART1 中断仅用于 TX 完成/续发链（不启用接收/错误中断） |
| OLED SCL | GPIO 输出（软件 I2C） | PB8 | 开漏输出、高速、无内部上下拉，初始高 | 外部 OLED 模块提供总线拉高；地址 0x78 |
| OLED SDA | GPIO 输出（软件 I2C） | PB9 | 开漏输出、高速、无内部上下拉，初始高 | 同上 |
| LED | GPIO 输出 | PC13 | 推挽输出、高速、初始高 | 低电平点亮；`LED_Init()` 熄灭 |
| K1 | GPIO 输入 | PB10 | 上拉输入，低有效 | 启动/停止 |
| K2 | GPIO 输入 | PB11 | 上拉输入，低有效 | 位置目标 +408（正转一圈） |
| K3 | GPIO 输入 | PA11 | 上拉输入，低有效 | 位置目标 −408（反转一圈） |
| K4 | GPIO 输入 | PA12 | 上拉输入，低有效 | 原程序未使用；第二阶段在主循环用于 State 受控恢复（仅停机+ADC有效+近竖直时生效，不启动电机） |
| SWD | SYS_JTMS/SWDIO、JTCK/SWCLK | PA13 / PA14 | Serial Wire 调试；JTAG 禁用 | 保留下载/调试能力 |
| HSE | RCC_OSC_IN/OUT | PD0 / PD1 | 8MHz 外部晶振 | — |

> K3/K4 标签在 CubeMX 中显式核对为 **K3=PA11、K4=PA12**。曾发现并修正初始生成标签相反的问题，最终 `.ioc` 与 `main.h` 一致。

### 引脚冲突检查

- PA0~PA7、PA9~PA14、PB0、PB8~PB13、PC13、PD0/PD1 均按上表独占使用；
- PB3/PB4/PA15 等 JTAG 引脚未占用；PA13/PA14 仅 SWD；
- PB8/PB9 作普通开漏 GPIO（不是硬件 I2C1），与原程序软件 I2C 一致；
- 未使用 DMA、SPI、硬件 I2C、USB、CAN、FreeRTOS；第三阶段遥测发送使用 HAL UART IT，未使用 DMA（设计理由见 [telemetry.md](telemetry.md) 3.2）。

## 3. 关键外设配置核对（来自生成代码）

### TIM1 — 1ms 控制节拍

生成于 `Core/Src/tim.c`：

- `htim1.Init.Prescaler = 71`
- `htim1.Init.Period = 999`
- `TIM_COUNTERMODE_UP`、`ClockDivision DIV1`、重复计数器 0
- 时钟源 `TIM_CLOCKSOURCE_INTERNAL`
- NVIC：`TIM1_UP_IRQn` 抢占优先级 0；`HAL_TIM_Base_MspInit()` 中使能 NVIC
- `Timer_Init()`：清 UIF、清计数器，随后 `HAL_TIM_Base_Start_IT(&htim1)` 启动；更新中断由 CubeMX 生成的 `TIM1_UP_IRQHandler` → `HAL_TIM_IRQHandler(&htim1)` → `HAL_TIM_PeriodElapsedCallback()` → `Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()` 依次调用。遥测每 5ms 组帧并只写入内存环形缓冲区，1ms 中断内无串口 HAL 调用、无阻塞发送。

### TIM2 — 20kHz 电机 PWM

生成于 `Core/Src/tim.c`、`Core/Src/gpio.c`/tim MSP 初始化：

- `htim2.Init.Prescaler = 35`、`Period = 99`
- `OCMode = TIM_OCMODE_PWM1`、`OCPolarity = HIGH`、`Pulse = 0`
- `HAL_TIM_PWM_ConfigChannel(..., TIM_CHANNEL_1)`，PA0 配置为 `GPIO_MODE_AF_PP`、`GPIO_SPEED_FREQ_HIGH`
- 时钟源内部时钟；72MHz 定时器时钟 / 36 / 100 = **20kHz**
- `PWM_Init()` 先 `__HAL_TIM_SET_COMPARE(..., 0)` 再 `HAL_TIM_PWM_Start()`；`Motor_SetPWM()` 写入 `0..100` 的 CCR1，占空比 0%~100%。

### TIM3 — 编码器接口

生成于 `Core/Src/tim.c`：

- `PSC = 0`、`ARR = 65535`、向上计数；
- `EncoderMode = TIM_ENCODERMODE_TI12`；
- `IC1Polarity = TIM_ICPOLARITY_RISING`、`IC1Selection = DIRECTTI`、`IC1Prescaler = DIV1`、`IC1Filter = 15`；
- `IC2Polarity = TIM_ICPOLARITY_FALLING`、`IC2Selection = DIRECTTI`、`IC2Prescaler = DIV1`、`IC2Filter = 15`；
- PA6、PA7 配置为 `GPIO_MODE_INPUT` + `GPIO_PULLUP`；
- 与原 `TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Falling)` 及两次 `TIM_ICInit` 滤波 0xF 一致。

`Encoder_Get()` 使用 `(int16_t)(now - prev)` 计算相邻 1ms 采样的有符号增量；原始极性不由软件翻转。

### ADC1 / ADC2 — 角度与电位器

生成于 `Core/Src/adc.c`：

- ADC 时钟：PCLK2/6 = 12MHz；ADC1、ADC2 独立模式；
- 分辨率：STM32F1 ADC 固定为 **12 位**（右对齐，结果 0~4095；CubeMX 的 F1 配置无独立 Resolution 项）；
- ADC1：`ScanConvMode=DISABLE`、`ContinuousConvMode=DISABLE`、`ExternalTrigConv=ADC_SOFTWARE_START`、`DataAlign=RIGHT`、`NbrOfConversion=1`；通道 8；`SAMPLETIME_55CYCLES_5`；PB0 模拟输入；
- ADC2：同单次/非扫描/软件触发/右对齐/Rank1；初始通道 2（PA2），采样 55.5 周期；PA2~PA5 均为模拟输入；运行时 `RP_GetValue()` 重新配置通道 2~5；
- 校准：`AD_Init()` 调用 `HAL_ADCEx_Calibration_Start(&hadc1)`；`RP_Init()` 调用 `HAL_ADCEx_Calibration_Start(&hadc2)`；CubeMX 生成代码不做校准；
- 角度读取在 TIM1 中断中直接用有界 EOC 轮询，不依赖 SysTick 超时（原因见 [模块说明](modules.md)）。

### USART1 — 230400 8N1（第三阶段：单向遥测发送）

生成于 `Core/Src/usart.c`，并与 [daolibai.ioc](../daolibai.ioc) 对照：

- 波特率 **230400**、8 位数据、1 停止位、无校验、无硬件流控；生成代码保留 `UART_MODE_TX_RX` 和 16 倍过采样，但应用层**只发送**；
- PA9 复用推挽、高速（USART1_TX）；PA10 上拉输入（USART1_RX，保留原 `GPIO_Mode_IPU` 语义），本阶段**不使用 RX**、不接 USB-TTL 的 TX；
- `NVIC.USART1_IRQn` 抢占优先级 1；`USART1_IRQn` 使能用于遥测 TX 中断链（TXE/TC；不启用接收/错误中断）；
- 生成的 `USART1_IRQHandler` 调用 `HAL_UART_IRQHandler(&huart1)`；`HAL_UART_TxCpltCallback()` 由遥测模块实现，用于标记发送块完成并链式调用 `Telemetry_Process()`；
- `main.c` **不再调用 `Serial_Init()`**：不调用 `HAL_UART_Receive_IT`，RXNE/接收错误中断不启用，固件不解析任何上位机下行字节。协议为单向只读监测，**无远程启动、电机控制、PID 调参、参数写入或固件升级命令**；
- 当前 USART1 TX 由 `other/Telemetry` 以 `HAL_UART_Transmit_IT()` 非阻塞占用（每块 ≤128 B，发送完成中断续发）；`Telemetry_Task1ms()` 在 1ms 中断中只将 42 B 帧写入 4096 B 环形缓冲区，不调用任何串口 HAL。旧 `other/Serial` 保留但未初始化，其阻塞发送不得与遥测混用；
- 吞吐核算：230400 8N1 每字节 10 bit，线路容量 23,040 B/s；200 Hz × 42 B = 8,400 B/s，链路占用约 **36.5%**。72 MHz 下 HAL 选择的 BRR ≈ 19.5（约 230.8 kbaud，标称误差约 +0.16%），**待实物示波器/上位机确认**；
- `.ioc` 显式设置 `USART1.BaudRate=230400`（其余为 CubeMX 异步串口默认 8N1/无流控），`Core/Src/usart.c` 显式生成 8B/1 停止位/无校验/无流控/PA9+PA10，二者一致。第三阶段**未执行 CubeMX CLI 重新生成**，此一致性为 `.ioc` 与生成代码的文本核对结果。
- 初始化流程：`MX_USART1_UART_Init()` 在 `main()` 的 USER CODE 2 之前完成 230400 8N1 配置并使能 `USART1_IRQn`；`Telemetry_Init()` 在 `State_Init()` 后、`Timer_Init()` 前初始化内存/诊断（不启动发送）；`main()` 不调用 `Serial_Init()`；首块由主循环 `Telemetry_Process()` 启动，后续由 TX 完成中断续发。

### GPIO 初始安全电平

由 `Core/Src/gpio.c` 的 `MX_GPIO_Init()` 设置：

- PB12/AIN1、PB13/AIN2：初始 **低**；
- PC13/LED：初始 **高**（熄灭）；
- PB8/OLED_SCL、PB9/OLED_SDA：开漏、初始 **高**（释放总线）。

在 `Motor_Init()` / `PWM_Init()` 之前，TIM2 未启动且 CCR1=0；因此从上电到应用初始化完成电机均无驱动。`Motor_Init()` 再次执行 `Motor_Stop()`（CCR=0、两方向脚低）。

## 4. NVIC 与中断优先级

| 中断 | 抢占优先级 | 子优先级 | 用途 |
|---|---|---|---|
| `TIM1_UP_IRQn` | 0 | 0 | 1ms 控制节拍（最高）；回调含 Pendulum → State → Telemetry（仅入队） |
| `USART1_IRQn` | 1 | 0 | 遥测 TX 完成/续发中断链（TXE/TC）；不启用接收/错误中断 |
| `SysTick_IRQn` | 15 | 0 | HAL 时基（OLED 延时、串口超时、校准超时） |

- 优先级分组：`NVIC_PRIORITYGROUP_4`（HAL 默认）。
- 原标准库工程用 `NVIC_PriorityGroup_2`，TIM1 抢占 2、USART1 抢占 1。本移植改为 **TIM1 最高（0）**、USART1 次之（1），确保 1ms 控制不被串口中断抢占。第三阶段优先级未变；USART1 中断只服务遥测 TX 完成/续发，1ms 中断本身不调用发送函数。详见 [差异说明](differences.md)。
- 所有阻塞操作（OLED 软件 I2C、旧 `Serial` 阻塞发送（当前未启用）、`HAL_Delay`、ADC2 调参轮询）均在主循环，不进入 TIM1 中断；遥测使用非阻塞 `HAL_UART_Transmit_IT()`，由主循环或发送完成回调启动/续发。TIM1 中断只做按键 tick、有界 ADC 采样、编码器读取、PID 运算、PWM/GPIO 写入、State 更新与遥测组帧/入队（只写内存）。
- `SysTick` 为最低优先级；这也是为什么角度 ADC 中断内不能使用依赖 `HAL_GetTick()` 的超时等待。

## 5. 时钟/中断配置来源核对清单

| 配置项 | `.ioc` | 生成代码 | 结论 |
|---|---|---|---|
| 系统主频 72MHz | `RCC.SYSCLKFreq_VALUE=72000000` | `PLLMUL=9`、`SYSCLK=PLLCLK` | 一致 |
| APB1 36MHz / 定时器 72MHz | `RCC.APB1CLKDivider=RCC_HCLK_DIV2` | `APB1CLKDivider=DIV2` | 一致 |
| ADC 12MHz | `RCC.ADCPresc=RCC_ADCPCLK2_DIV6` | `AdcClockSelection=RCC_ADCPCLK2_DIV6` | 一致 |
| TIM1 1ms | `Prescaler=71, Period=999` | 同 | 一致 |
| TIM2 20kHz | `Prescaler=35, Period=99` | 同 | 一致 |
| TIM3 编码器 | `EncoderMode=TI12`、滤波 15、IC2 Falling、PSC 0、ARR 65535 | 同 | 一致 |
| ADC1 IN8 / ADC2 IN2..5 | 引脚与通道配置 | 同 | 一致 |
| USART1 230400 | `USART1.BaudRate=230400` | `huart1.Init.BaudRate = 230400` | 一致（第三阶段；文本核对，未重新运行 CubeMX CLI） |
| USART1 8N1 / 无流控 / PA9 TX、PA10 RX | `.ioc` 仅显式列出 `BaudRate`/`VirtualMode`，其余为异步串口默认值 | 8 位、1 停止位、无校验、无流控、PA9 AF_PP、PA10 上拉输入、`UART_MODE_TX_RX` | 一致；应用层单向、不启用接收 |
| 中断优先级 TIM1=0 / USART1=1 / SysTick=15 | `NVIC.TIM1_UP_IRQn`、`NVIC.USART1_IRQn`、`NVIC.SysTick_IRQn` | 同 | 一致；USART1 中断仅用于遥测 TX 完成链，不用于接收解析 |
| 栈/堆 | `StackSize=0x1000`、`HeapSize=0x400` | 链接脚本 `_Min_Stack_Size=0x1000`、`_Min_Heap_Size=0x400` | 一致 |

> 前两阶段本表由 `.ioc`、`Core/Src/tim.c`、`adc.c`、`usart.c`、`gpio.c`、`main.c` 与链接脚本逐项对照，并经 CubeMX 6.15.0 重新生成验证（生成文件与仓库一致）。第三阶段仅将 USART1 波特率改为 230400；本次只做了 `.ioc` 与 `Core/Src/usart.c` 的文本一致性检查，**未执行 CubeMX CLI 重新生成验证**，重新生成兼容性沿用第二阶段记录。
