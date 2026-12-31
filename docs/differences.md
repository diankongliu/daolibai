# 与原标准库工程的差异说明

对照对象：`reference/15-倒立摆`（原始 Keil 标准外设库工程，未修改）。以下区分：

- **保留项**：功能、算法、参数、周期、时序、接口语义；
- **安全相关改动**：为避免原程序在停机、重启、采样失败、并发访问下的风险而做，单独编号；
- **其他移植差异**：HAL/CubeMX/工具链带来的结构变化。

> **阶段说明**：第 1~6 节保留第一/二阶段的差异记录；其中与当前实现不同的旧口径已就地标注（例如 USART1 已改为 230400 单向遥测、旧 `Serial` 不再初始化）。第三阶段的全部增量见[第 7 节](#7-第三阶段新增usart1-单向遥测与上位机增量改动)。

## 1. 总体结构差异

| 项目 | 原标准库工程 | 本 HAL 工程 |
|---|---|---|
| 外设初始化 | `Hardware/*.c`、`System/Timer.c` 内直接操作寄存器库 | CubeMX 生成的 `MX_GPIO/ADC1/ADC2/TIM1/TIM2/TIM3/USART1_Init` 负责底层配置；模块 `*_Init()` 负责启动、校准、安全初值 |
| 控制中断 | `main.c` 中直接定义 `TIM1_UP_IRQHandler` | CubeMX 生成的 `TIM1_UP_IRQHandler` → `HAL_TIM_IRQHandler` → `HAL_TIM_PeriodElapsedCallback`（`Timer.c`）→ `Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()`（第三阶段；遥测只写内存环）；**无重复中断函数** |
| 业务逻辑 | 全在 `main.c` 中断/主循环 | 独立到 `other/Pendulum/Pendulum.c`；参数集中到 `Pendulum_Config.h` |
| 启动顺序 | main 内直接调用各模块 Init | CubeMX 先初始化外设，再按原顺序调用模块 Init（第三阶段在 `State_Init()` 后为 `Telemetry_Init()`，不再调用 `Serial_Init()`），最后启动 TIM1 |
| 头文件依赖 | `stm32f10x.h`、`stm32f10x_conf.h` | `main.h`/`stm32f1xx_hal.h`；工程中已无标准外设库源码参与编译 |
| 构建 | Keil MDK 工程 | CMake + Ninja + arm-none-eabi-gcc（STM32CubeMX 的 CMake 目标） |
| 原始工程 | — | 完整保留在 `reference/15-倒立摆/`，源文件未改动 |

## 2. 严格保留的控制基准

| 项目 | 保留情况 |
|---|---|
| 系统时钟 | HSE 8MHz × 9 = 72MHz；APB1=36MHz、APB2=72MHz、ADC 12MHz；Flash 2 等待周期。由验证后的 CubeMX 配置生成，未改主频 |
| TIM1 | PSC=71、ARR=999、内部时钟、向上计数、更新中断；1ms |
| TIM2 | PSC=35、ARR=99、PWM 模式 1、高极性、初始 CCR=0；20kHz；PA0 |
| TIM3 | 编码器 TI12 双通道；PSC=0、ARR=65535；IC1/IC2 滤波 15；IC1 Rising、IC2 Falling；PA6/PA7 上拉 |
| ADC1/ADC2 | 12MHz ADCCLK；单次、非扫描、软件触发、右对齐、Rank1；采样时间 55.5 周期；ADC1_IN8=PB0，ADC2_IN2..5=PA2..PA5 |
| USART1 | 第一阶段为 9600、8 数据位、1 停止位、无校验、无流控；PA9/PA10；RX 上拉。**第三阶段已改为 230400 8N1 单向遥测发送**（PA9 TX；PA10 RX 保留上拉、不使用；不启用接收中断）；见第 7 节 |
| 角度 PID | `Kp=0.28, Ki=0.01, Kd=0.36`；目标初值 `CENTER_ANGLE=2010`；`OutMax=100, OutMin=-100` |
| 位置 PID | `Kp=0.4, Ki=0, Kd=4`；目标初值 0；`OutMax=100, OutMin=-100` |
| `PID_Update` 算法 | 逐行保留：误差、积分（仅 Ki≠0 累加，否则清零）、微分 `Kd*(Error0-Error1)`、输出限幅；**未加抗积分饱和、未改积分/微分公式、未加 dt 归一化** |
| 中心区间/安全范围 | `CENTER_ANGLE=2010`、`CENTER_RANGE=500`；严格开区间 `(1510, 2510)`，边界值也停机 |
| 串级结构 | 角度内环 5ms；位置外环 50ms；同一拍先内后外；`AnglePID.Target = CENTER_ANGLE - LocationPID.Out` |
| 电机输出 | 角度环 Out 直接转 `int8_t` 给 `Motor_SetPWM`（截断取整，与原隐式转换一致）；符号逻辑正转 AIN1=0/AIN2=1、反转相反 |
| 位置目标 | K2 +408、K3 -408；限幅 ±4080；K4 原程序保留不用（第二阶段用于 State 受控恢复） |
| OLED | 原 36 个函数/23 个公开 API、显存、显示布局、字模文件、版权注释保留；仅底层引脚与 printf 安全化 |
| 串口 | 原 API 全部保留（第一阶段 9600、无上层协议、无周期发送）；**第三阶段旧 `Serial` 保留但不初始化，不得与遥测混用；当前 USART1 由 `Telemetry` 以 230400 非阻塞发送占用**；见第 7 节 |
| 电位器调参 | 接口与计算公式保留，默认关闭；不默认读取/修改 PID |
| 未加入 | FreeRTOS、强化学习、自动起摆；第一阶段无新上位机协议。**第三阶段新增单向遥测与只读上位机（见第 7 节），仍未加入下行控制/调参、远程启动、应用层重传、DMA** |

## 3. 安全相关改动（单独记录）

以下改动超出“机械搬运”，是为满足安全性/实时性要求而做的必要调整。每项都列出行为影响，便于实物验收与回退判断。

### S1. 明确的安全停机与上电默认停止

- CubeMX 将 PB12/PB13 初始为低、TIM2 未启动且 CCR1=0；`Motor_Init()` 启动 PWM 前先写 CCR1=0，随后调用新增 `Motor_Stop()`。
- 新增 `Motor_Stop()`：先 `PWM_SetCompare1(0)`，再把 AIN1、AIN2 同时拉低，使 TB6612 处于滑行停止（coast）。
- 停止状态每个 1ms 都再次调用 `Motor_Stop()`，作为输出级的持续失效保护。
- **影响**：原程序停止时调用 `Motor_SetPWM(0)`，方向脚为 AIN1=0/AIN2=1（CCR=0，电气上同样无驱动）；本移植停机时两方向脚均为 0。`Motor_SetPWM(0)` 仍保留原方向脚逻辑，以保持接口语义。滑行停止不等于机械刹车，摆杆仍会自然倒下。

### S2. K1 启动门限

- 原程序 K1 无条件翻转 `RunState`，随后 1ms 中断若角度越界会立即停掉；会出现短暂“启动”状态。
- 本移植 `Pendulum_ToggleRun()` 只有在 **ADC 已校准、最近一次采样有效、角度严格在中心区间内** 时才进入运行；否则保持停止并输出 0。
- **影响**：在区间外按 K1 不启动（原程序也不会真正运行）；需要先把摆杆扶到中心区间内再松手按 K1。无自动起摆。

### S3. 停止/重启时复位 PID 历史与分频相位

原程序在停止时不清理 `Error0/Error1/ErrorInt/Out`，再次启动会带着旧积分与旧误差，可能造成积分残留、微分冲击；分频计数也不复位。本移植：

- `Pendulum_StopControl()`（K1 停止、角度越界、ADC 失效共用）：
  - `RunState=0`、`Motor_Stop()`、`LED_OFF()`；
  - `s_angleLoopCount=0`、`s_positionLoopCount=0`；
  - `AnglePID.Target` 回到 `CENTER_ANGLE`；
  - `PID_Reset(&AnglePID, Angle)`、`PID_Reset(&LocationPID, Location)`；
  - **保留** `LocationPID.Target`（停机期间 K2/K3 预置的位置目标不丢）。
- `PID_Reset()`：`Actual=当前值`，`Error0=Error1=Target-Actual`，`ErrorInt=0`，`Out=0`；因此重启后第一次 PID 更新没有旧微分冲击/旧积分残留。`PID_Update()` 公式未改。
- 启动时两个分频计数清零：启动后第 5ms 首次角度环、第 50ms 首次位置环；启动至首个 5ms 保持电机停止。
- **影响**：重启后的瞬态与原始“带旧状态重启”不同，但这是安全要求；正常连续运行段算法一致。停止时 OLED 的 `Out` 显示 0，而原程序保留上次输出值；`Tar` 角度回中值，位置目标保留。

### S4. ADC 采样失败/超时立即停机

- 原 `AD_GetValue()` 在 `while(EOC == RESET)` 中无限等待；硬件异常会使 1ms 中断卡死，电机停在最后一次输出。
- 新增 `AD_GetValueChecked()`：先检查 ADC 上电状态，再以 1000 次上限轮询 EOC；失败/超时立即返回 false。`Pendulum_Update1ms()` 在当拍立即停机、复位 PID，**不会用旧角度继续控制**。
- ADC1 在 `AD_Init()` 中校准并试采一次；校准失败时 `AD_IsReady()=false`，禁止启动。
- **不在 TIM1 ISR 中使用 HAL 的 tick 超时接口**：TIM1 优先级高于 SysTick，依赖 `HAL_GetTick()` 的超时在 ISR 内可能永不递增。改用固定循环上限；超时后只恢复软件状态，下一拍重试，避免在 ISR 内调用可能依赖 tick 的 `HAL_ADC_Stop()`。
- **影响**：ADC 偶发失败会使系统停机（安全侧），需确认传感器恢复后重新按 K1；OLED 的 `Act` 保留最后一次有效值用于显示，但该值不再用于控制。传感器断线若仍输出有效电压，ADC 不会报超时，仍依赖中心区间判断，见风险文档。

### S5. 越界检测时序不变且更明确

- 每个 1ms 采样后、PID 更新前检查；边界值 1510/2510 与外侧均立即停机。与原始判断顺序一致（原始也在 PID 前检查）。
- 若本来停止，越界只继续维持 `Motor_Stop()`，不会误启动。

### S6. 编码器回绕与读取方式

- 原 `Encoder_Get()` 读 CNT 后立即写 0，读取与清零之间可能丢脉冲；本移植用上次计数快照差值 `(int16_t)(now - previous)`，自然处理 0↔65535 回绕，不丢读取窗口脉冲。
- 计数方向和 TIM3 极性配置完全保留；软件不额外取反。
- **影响**：正常 1ms 增量下与原语义一致（返回上次调用后的有符号增量）；极高的单拍计数若超过 ±32767 会产生歧义（16 位极限，见风险）。

### S7. 位置累计改为 `int32_t`

- 原 `int16_t Location` 在长期累计后必然溢出；本移植改为 `int32_t`（`Location` 及 PID.Actual 赋值），`Speed` 仍为每次 1ms 的 `int16_t` 增量。
- **影响**：相同速度下显示/控制值在 int16 范围内时一致；越过 32767 后不再回绕，而是继续按 int32 增长。`Pendulum_Init()` 仍将位置清零。

### S8. 共享变量与临界区

- `RunState`、`Angle`、`Speed`、`Location`、ADC 状态、按键/串口共享标志加 `volatile`；主循环对 PID/目标/状态的写与一致快照读取放入短临界区（`Critical_Enter/Exit`，保存/恢复 PRIMASK）。
- `Pendulum_GetSnapshot()` 在临界区复制参数、目标、输出、测量值；OLED 只读快照，不直接读取半更新结构。
- K2/K3 的位置目标修改、PID 调参也走临界区；`Key_GetNum`、`Serial_Get*`、`AD_*` 对共享变量的访问均有保护。
- **影响**：主循环被 TIM1 抢占的短窗口内数据一致；关闭中断的时间仅为内存复制/短计算，不包含 OLED/串口/ADC2 阻塞操作。

### S9. PWM 输出双重限幅

- PID 输出在 `PID_Update()` 内限幅 ±100；`Motor_SetPWM()` 再次限幅 -100..100（防止 `-128` 取反溢出），`PWM_SetCompare1()` 再次将 CCR 限幅 0..100。
- **影响**：正常 PID 输出范围与原程序一致；异常/误调用不会输出 >100% 占空比。

### S10. 中断优先级调整

- 原标准库：`NVIC_PriorityGroup_2`，USART1 抢占 1、TIM1 抢占 2（串口可抢占控制定时器）。
- 本移植：`NVIC_PRIORITYGROUP_4`，TIM1 抢占 0、USART1 抢占 1、SysTick 15。
- **影响**：1ms 控制中断最高优先级，串口中断不会延迟控制；旧 `Serial` 保留但不启用（阻塞发送不得与遥测混用）。第三阶段优先级**未变**：USART1 中断只服务遥测 TX 完成/续发，1ms 中断只把帧写入内存环、不调用串口发送（详见第 7 节与 [telemetry.md](telemetry.md)）。若后续加入更高实时性外设需重新评估优先级。

### S11. 初始化错误与硬件异常关断

- `Error_Handler()` 在关中断后调用 `Motor_Stop()`、`LED_OFF()` 再停机（例如 PWM/编码器/定时器启动失败）。
- NMI/HardFault/MemManage/BusFault/UsageFault 处理函数中调用 `Fault_SafeStop()`：直接写 `TIM2->CCR1=0`、复位 AIN1/AIN2、PC13 置高，**不依赖 HAL、库函数或栈**，尽量在栈溢出/内存破坏等异常下撤销电机驱动。
- **影响**：异常后系统仍停在死循环（无看门狗/复位恢复），但电机不再保持故障前 PWM；此为额外安全层，不替代硬件急停。

### S12. 栈/堆提升与浮点格式化

- `OLED_Printf` 需显示 `%f`。CMake 增加 `-Wl,-u,_printf_float`；newlib-nano 的浮点 `printf` 通过 `_dtoa_r` **使用 `malloc`**，因此堆从 512B 提升到 **1KB**；同时栈从 1KB 提升到 **4KB**（`ProjectManager.StackSize=0x1000`、`HeapSize=0x400`）。
- **影响**：Flash/RAM 占用上升（第一阶段 Release 32,568B Flash / 7,488B RAM；加入 State 后为 33,924B / 7,584B，含栈/堆预留）；未在实物上测栈高水位，见风险文档。

### S13. OLED 字符串格式化防溢出

- `OLED_Printf()` 保留 256 字节缓冲区与全部格式字符串，将 `vsprintf` 改为 `vsnprintf(String, sizeof(String), ...)`；超过 255 字符会安全截断，而不是越界写内存。
- `OLED_GPIO_Init()` 不再重复配置 GPIO/RCC，只做 100ms 上电等待与释放总线；PB8/PB9 开漏、初始高由 CubeMX 配置。
- **影响**：正常 PID 显示内容不变；上电等待由原来的忙等循环改成 `HAL_Delay(100)`（约 100ms）；显示/绘图/字模逻辑未改。

### S14. 串口健壮性

- 发送 `HAL_UART_Transmit` 每字节 100ms 超时（原为死等 TXE）；超时返回值被忽略，保留 void API。
- 接收改为 `HAL_UART_Receive_IT` + `HAL_UART_RxCpltCallback` 重新 arm；增加 `HAL_UART_ErrorCallback` 清 PE/FE/NE/ORE 并恢复接收。
- `Serial_Printf` 用 `vsnprintf` 防 100 字节缓冲溢出；`Serial_SendString` 索引改 `uint16_t` 防 >255 字节回绕；`Serial_GetRxFlag/Data` 加临界区。
- GCC printf 重定向改用 `__io_putchar`（保留 `syscalls.c` 的弱 `_write`）；原 Keil `fputc` 移除。
- **影响**：API 不变；无新协议；不用于 TIM1 ISR。收发时序/回调在实物上未验证。

> **第三阶段更新**：以上 S14 仅描述**保留但不再初始化**的旧 `Serial` 模块（`main.c` 不调用 `Serial_Init()`，接收中断不启用）。当前 USART1 遥测路径不使用阻塞发送/`Serial_Printf`，见第 7 节。

### S15. 电位器采样超时与恢复

- `RP_GetValue()` 从无限等待改为 10ms 超时；超时/失败返回 0，并 `HAL_ADC_Stop` 恢复 READY；非法通道号直接返回 0（原程序会沿用上一次通道配置）。
- 每次调用都会重新配置通道、Rank1、55.5 周期采样；成功路径也会 Stop，保证下一次可独立启动。
- **影响**：仅可选调参路径使用；默认关闭，不影响控制基准。`RP_Init()` 仍执行 ADC2 校准。

## 4. 非安全/结构性的移植差异

1. **函数命名/语义**：核心模块函数名保留；新增 `Motor_Stop`、`PID_Reset`、`AD_GetValueChecked/IsReady/GetErrorCount`、`RP_IsReady`、`Key_GetState`、`Pendulum_*`、`Fault_SafeStop`、`__io_putchar`。`AD_GetValue()` 仍返回 uint16_t，但失败时返回最近有效值，控制层必须使用 `AD_GetValueChecked()`。
2. **按键模块**：扫描静态变量从函数内 static 移到文件级 static，以便 `Key_Init()` 统一复位；20ms 分频、松手触发、优先级 K1>K2>K3>K4 不变。`Key_Tick()` 仍由 1ms 中断调用。
3. **LED**：`LED_Turn()` 用 `HAL_GPIO_ReadPin` 替代读 ODR；推挽输出下等价。LED 的运行时控制在 `Pendulum` 启动/停止临界区内完成，而非主循环轮询。
4. **主循环**：无 LED 操作；读按键→处理→可选 RP→快照→OLED。OLED 全屏刷新仍在主循环，与原始慢刷新特性一致；控制不依赖主循环。 
5. **键码变量**：原全局 `KeyNum` 改为 main.c 内 `static uint8_t KeyNum`，只影响可见性，不影响行为。
6. **timer 回调**：控制代码不再写在 `main.c` 的 `TIM1_UP_IRQHandler` 中；`Timer.c` 中 `HAL_TIM_PeriodElapsedCallback` 是唯一入口。CubeMX 生成的 `TIM1_UP_IRQHandler` 是唯一中断定义。 
7. **main 启动顺序**：在 AD_Init 后增加 `Pendulum_Init()`；第二阶段在 Pendulum 后增加 `State_Init()`；第三阶段依次为 `State_Init()` → `Telemetry_Init()`（不再调用 `Serial_Init()`）→ `Timer_Init()`。Timer 仍最后启动；`MX_*_Init` 由 CubeMX 在 USER CODE 2 之前调用。模块 Init 不再重复配置 GPIO/时钟/外设。
8. **OLED**：底层 `GPIO_WriteBit` → `HAL_GPIO_WritePin`；`RCC`/GPIO 初始化删除；100ms 延时；`vsnprintf`；其余与原版逐行一致（字模未改）。
9. **Serial（第三阶段保留但不启用）**：接收中断从模块内自定义 `USART1_IRQHandler` 改为 HAL 回调；`fputc` → `__io_putchar`；`vsprintf`→`vsnprintf`；索引类型/超时/错误恢复见 S14。第三阶段 `main.c` 不再调用 `Serial_Init()`，USART1 接收中断不启用；当前串口路径见第 7 节。
10. **RP**：初始化只校准 ADC2；每次采样重新配置通道并 Stop；非法 n 返回 0；见 S15。
11. **PWM/Motor**：`PWM_SetCompare1` 增加 0..100 限幅；`Motor_SetPWM` 增加 -100..100 限幅；`Motor_Stop` 新增；`PWM_Init`/`Encoder_Init` 启动失败进入 Error_Handler。
12. **CMake/链接**：`CMakeLists.txt` 显式列出 `other/` 源文件与包含路径；`-Wl,-u,_printf_float`；后处理生成 `.hex/.bin`；`OLED_Data.c` 用源文件属性关闭原始大括号初始化警告（数据未改）；链接脚本栈/堆调整。第三阶段再加入 `other/Telemetry/Telemetry.c` 及包含路径。CubeMX 源列表由 `cmake/stm32cubemx/CMakeLists.txt` 管理。
13. **CubeMX 配置**：在用户原有空工程（仅 RCC/SYS）上扩展，新增 ADC/TIM/USART/GPIO；未重建工程；`.ioc` 保持 RCC 72MHz、SYS Systick、SWD 等原配置。USART RX 上拉与原始 IPU 一致。第三阶段仅把 USART1 波特率改为 230400 并同步 `Core/Src/usart.c`；**未执行 CubeMX CLI 重新生成验证**（`.ioc` 与生成代码为文本核对一致）。
14. **生成代码警告**：CubeMX CLI 日志会有与 MCU 无关的 `VP_RIF_VS_RIF1` 提示（原空工程同样出现），生成文件正确；不属于工程编译警告。最终 Release/Debug 编译均 0 警告。

## 5. 保留但尚未修复的原始特性/问题

- **无抗积分饱和**：`PID_Update` 保留原始积分方式；位置环 Ki=0，角度环 Ki=0.01。长时间大误差时角度积分仍可能累积（输出限幅），仅靠停机/重启复位，不改变算法。详见风险文档。
- **K2/K3 运行中修改目标**：与原程序一样，外环 Kd=4 会对目标阶跃产生微分响应（可能瞬时饱和）；本阶段不改变该算法行为。建议首次实机在停机状态预置目标或谨慎操作。
- **速度/角度无软件滤波**：保留原始直接采样；ADC 噪声与机械抖动可能引起电流/力矩抖动。
- **无自动起摆**：K1 只能在摆杆位于中心区间内时启动；需要人工扶正。
- **无看门狗/故障记录/自动恢复**：异常处理仅尽力关断；需断电/复位恢复。
- **主循环 OLED 慢刷新**：软件 I2C 全屏刷新占用主循环；K1/K2/K3 读取与显示刷新会被人机界面延迟，但安全停机由 TIM1 保证。
- **串口（第一阶段基线：9600 且无新协议；第三阶段已变更）**：第一阶段现有收发 API 可用但未用于控制/遥测；第三阶段已改为 230400 单向遥测，旧 `Serial` 保留但不初始化，**不得**与遥测混用，不能把 `Serial_*` 放到 ISR。当前口径见第 7 节。
- **原始 OLED 1.3 寸注释**：`OLED_SetCursor()` 内 `X += 2` 仍注释；本套件 0.96 寸 SSD1306 适用，若换 SH1106 1.3 寸屏需按原注释调整。
- **位置目标 ±4080 是软件限位**：机械限位/线缆仍需物理保护。
- **电机功率级/电流保护**：TB6612 STBY、供电、过流、机械限位不在固件范围内。

## 6. 第二阶段新增：State 状态采集（增量改动）

第一阶段已验证成功的 PID 控制逻辑、参数、5ms/50ms 周期、OLED、LED、按键语义和所有原驱动保持不变。第二阶段只新增数据质量估计层：

| 项目 | 内容 |
|---|---|
| 新增模块 | `other/State/State.c/.h`、`State_Config.h`；四维 `theta/theta_dot/alpha/alpha_dot`（SI 单位） |
| 接入点 | `Core/Src/main.c` 在 `Pendulum_Init()` 后、`Timer_Init()` 前调用 `State_Init()`；`other/Timer/Timer.c` 在 `Pendulum_Update1ms()` **之后**调用 `State_Update1ms()` |
| 数据源 | 复用 Pendulum 的 `Angle`、`Speed`、`Location` 与 `angleValid` 快照；State 本身不读 ADC/编码器、不写控制量 |
| 配置 | 408 counts/rev、`CENTER_ANGLE=2010`（共享）、标称 704.6 counts/rad、方向、采样周期、速度窗口/截止频率、盲区/包络/武装/尖峰/间隙阈值集中到 `State_Config.h` |
| 线程安全 | `State_GetSnapshot()` 短临界区复制；`State_Reset()`、`State_CalibrateThetaZero()`、`State_IsFullyValid()` 临界区；ISR 只写独立 State 数据 |
| 盲区/异常 | 近竖直武装窗口 ±64 码；靠轨 `raw<=8/>=4087`；工作包络 ±150°；相邻有效摆角跳变 >0.1 rad；编码器单拍 >12 counts/ms 尖峰；ADC 连续缺失 N 拍按 N+1 采样周期放大阈值并封顶 10 拍；锁存不自动解除 |
| K4 受控恢复 | 原未使用的 K4 现在用于 `State_Reset()`：仅 PID 停止、ADC 当前有效、摆杆位于近竖直 ±64 码窗口时按下并松开 K4 才清除 State 锁存；不满足则拒绝；不启动电机、不点亮 LED、不改变 RunState；直接调用 `State_Reset()` 也执行相同校验 |
| 启动限制 | 摆杆下垂于盲区上电时，浮空 ADC 可能看似正常；单电位器无法从单次读数区分，需按 [state.md](state.md) 竖直上电/Reset 操作规程，必要时加硬件偏置。State 有效位**不是** PID 安全联锁，控制层未改 |
| 保留 | 第一阶段的所有安全增强（PID 复位、停机、故障关断、OLED `vsnprintf`、栈/堆等）不变 |
| 未加入 | 新上位机协议、串口状态流、神经网络推理/训练、自动起摆、FreeRTOS（以上为第二阶段口径） |

**对实时性的影响**：State 放在控制之后执行，原控制顺序/K1/K2/K3/OLED 不变；K4 只在主循环按键松手时触发受控 State 恢复，不参与 1ms 控制；新增 1ms ISR 计算量为固定次数的整数/软浮点运算，Release 下粗估约 20–40µs（需 DWT 实测）。若启用 `STATE_TIMING_PROFILE_ENABLE=1`，快照可给出实测周期数；默认关闭。详见 [state.md](state.md)。

> **第三阶段更新**：第二阶段“未加入新上位机协议/串口状态流”的口径已由第三阶段取代；当前新增单向遥测协议与只读上位机，仍**没有**下行控制/调参、远程启动、神经网络推理/训练、自动起摆或 FreeRTOS。详见下一节。

## 7. 第三阶段新增：USART1 单向遥测与上位机（增量改动）

第三阶段保留第一阶段已验证的 PID/安全/OLED/按键语义，以及第二阶段的 State 估计；下表只列第三阶段增量与当前口径。协议唯一依据为 [telemetry-protocol.md](telemetry-protocol.md)，下位机实现与上板清单见 [telemetry.md](telemetry.md)。

| 项目 | 内容 |
|---|---|
| 新增下位机模块 | `other/Telemetry/Telemetry.c/.h`、`Telemetry_Config.h`：协议 v1 编码、CRC-16/CCITT-FALSE、5ms 采集、4096B 环形缓冲区、非阻塞 UART IT 发送、诊断与 TX 完成回调 |
| 上位机 | `host/`：只读接收/解析 200Hz 遥测、显示、记录 CSV 与测试；依赖、启动、界面、CSV 与测试结果统一以 [host/README.md](../host/README.md) 为准（实测 42 passed pytest + 离屏 UI 冒烟 PASS，见 [verification.md](verification.md) 6.5） |
| USART1 物理层/方向 | 由 9600 改为 **230400 8N1、无流控**；PA9=TX（复用推挽）、PA10=RX（上拉输入，保留但不使用）；**单向 STM32→上位机**；无下行命令、远程启动、调参、参数写入或固件升级 |
| 接收/旧 Serial | `main.c` 不再调用 `Serial_Init()`；不调用 `HAL_UART_Receive_IT`，不启用接收中断；旧 `other/Serial` 保留在仓库中但未初始化，其 `HAL_UART_Transmit` 阻塞发送/`printf` **不得**与遥测混用 |
| 中断优先级 | TIM1=0、USART1=1、SysTick=15，**未变**；USART1 中断只用于遥测 TX 完成/续发链（TXE/TC；不启用接收/错误中断）；**1ms 中断只组帧入内存，不调用串口 HAL，不阻塞发送** |
| 1ms 回调顺序 | `Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()`；遥测每 5 个 1ms 节拍（5、10、15…ms）采一帧，首帧 `timestamp=5`、`seq=1` |
| 快照读取/同拍 | 遥测在同一个短临界区内读 `State_GetSnapshot()`、`Pendulum_GetSnapshot()`、`Motor_GetAppliedPWM()`；四维状态、ADC/编码器原始量、实际 PWM 与状态位对应同一控制拍；遥测不触发 ADC/编码器，不写 PID/State/Motor |
| 实际 PWM 记录 | `Motor_SetPWM()` 记录限幅并转换为方向脚/CCR 后真正施加的值；`Motor_Stop()` 记录 0；`Motor_GetAppliedPWM()` 只读返回；`pwm_applied` 不是 PID 浮点输出 |
| Pendulum 诊断字段 | `Pendulum_Snapshot_t` 末尾新增 `angleLoopUpdated`/`positionLoopUpdated`/`safetyStopTriggered`/`safetyStopCount`，只读、不参与控制；用于 `pid_state` 的 RUN、ANGLE_LOOP_UPDATED、POSITION_LOOP_UPDATED、ADC_SAMPLE_VALID 位；`safetyStopCount` 让 `SAFETY_STOP_TRIGGERED` 事件跨 5ms 帧保留到下一成功帧报告一次 |
| 环形缓冲与溢出 | 4096B 固定环（约 97 帧/485ms），只存完整帧；满则整帧丢弃、`frames_dropped++`，序号仍消耗；无动态内存 |
| 发送路径 | 主循环或 `HAL_UART_TxCpltCallback()` 调用 `Telemetry_Process()`，从环取 ≤128B 到静态暂存，`HAL_UART_Transmit_IT()` 非阻塞启动；启动失败回滚不丢数据并计 `tx_errors`；回调丢失时主循环在 HAL READY 时自愈；**未使用 DMA**（设计选择与理由见 telemetry.md 3.2） |
| 诊断 | `Telemetry_GetDiagnostics()` 暴露 frames_captured/queued/dropped、tx_chunks/errors、环容量/占用/高水位、last_seq/last_timestamp、DWT `task_cycles_last/max`（默认 `TELEMETRY_TIMING_PROFILE_ENABLE=1`）；无主机侧诊断下行 |
| 协议 | 42B 帧：`AA 55`、version=1、payload_len=32、seq u32 LE、payload 32B、CRC16 CCITT-FALSE（覆盖偏移 2..39，小端）；字段/位定义/黄金向量见 [telemetry-protocol.md](telemetry-protocol.md) |
| 吞吐 | 42B×200Hz=8,400B/s；230400 8N1 线路 23,040B/s；链路占用约 36.5% |
| 初始化/主循环 | `main()` 顺序：… → `State_Init()` → `Telemetry_Init()` → `Timer_Init()`；主循环每轮先调用 `Telemetry_Process()`，再处理按键/OLED；`Timer.c` 回调增加 `Telemetry_Task1ms()` |
| 未修改 | PID 参数/算法/限幅、安全保护、1ms/5ms/50ms 周期、启动相位、K1~K4、OLED、State 的数值/锁存逻辑均未改 |
| 未加入 | 下行命令/远程控制/调参、应用层重传、FreeRTOS、强化学习、DMA、新滤波/观测器 |
| 构建/测试 | Release 35,476B Flash / 11,912B RAM；Debug 49,388B / 11,928B；0 警告/错误；C 主机测试 150+243+551=**944 项、0 失败**；Python 42 项 pytest + 离屏 UI 冒烟通过，见 [host/README.md](../host/README.md) 与 [verification.md](verification.md) 6.5 |
| 验证状态 | 编译与 C 主机测试已执行；**本环境无开发板，第三阶段实物串口/200Hz/DWT/长时间稳定性未验证**；第三阶段未执行 CubeMX CLI 重新生成验证 |

**关键实时性约束**：1ms 中断不调用串口 HAL、不做阻塞等待；遥测发送由主循环/发送完成中断链承担。发送期间 TIM1（优先级 0）仍可抢占 USART1（优先级 1），控制节拍不被串口阻塞。`docs/telemetry-protocol.md` 第 4~6 节给出采样时序、吞吐与异常恢复；`docs/telemetry.md` 第 8 节给出上板验收步骤。
