# 代码模块与功能说明

## 1. 总体架构

```text
                         ┌─────────────────────────────────────────────┐
TIM1 更新中断 (1ms, prio 0)│ Core/Src/stm32f1xx_it.c                    │
  TIM1_UP_IRQHandler ───▶│ → HAL_TIM_IRQHandler(&htim1)                │
                         │ → Timer.c 回调                              │
                         │ → Pendulum_Update1ms()   控制/安全/PID      │
                         │ → State_Update1ms()      四维状态           │
                         │ → Telemetry_Task1ms()    每5ms 入环(仅内存) │
                         └──────────────────┬──────────────────────────┘
                                            │
       ┌────────────────────────────────────┼────────────────────────────────┐
       ▼                                    ▼                                ▼
  Key_Tick()                  AD_GetValueChecked(&angle)         Encoder_Get()
  (20ms 扫描/松手触发)          (ADC1_IN8, 有界轮询)              (TIM3 增量)
                                       │
                                       ▼
                       Angle / Speed / Location(int32_t)
                                       │
                    安全判断：ADC 有效 且 1510 < Angle < 2510 ?
                        │ 否                                  │ 是
                        ▼                                     ▼
                  立即停机、清 PID                    每 5ms: 角度环 PID
                  历史、LED 灭                        → Motor_SetPWM()
                                                      每 50ms: 位置环 PID
                                                      → AnglePID.Target 修正
                                       │
                                       ▼（同拍只读快照）
                     State_GetSnapshot / Pendulum_GetSnapshot /
                     Motor_GetAppliedPWM → 编码 42B + CRC → 4096B 环
                                       │
主循环 (main)                          ▼
  Telemetry_Process() ── 取 ≤128B → HAL_UART_Transmit_IT()（立即返回）
  Key_GetNum()                         ▲
    K1 → Pendulum_ToggleRun()          │ TX 完成回调链式续发
    K2/K3 → Pendulum_TargetPositionStep()  USART1 中断 (prio 1)
  Pendulum_GetSnapshot() → OLED 显示    USART1_IRQHandler → HAL_UART_IRQHandler
  可选：RP_GetValue() 调参（默认关闭）    → HAL_UART_TxCpltCallback → Telemetry_Process()
                                        （不启用接收中断；无下行命令）
```

## 2. 文件与职责

| 目录 | 文件 | 主要接口 | 职责 |
|---|---|---|---|
| `other/Pendulum` | `Pendulum.c/.h`、`Pendulum_Config.h` | `Pendulum_Init`、`Pendulum_Update1ms`、`Pendulum_ToggleRun`、`Pendulum_TargetPositionStep`、`Pendulum_GetSnapshot`、`Pendulum_Set*Tunings` | 倒立摆状态机、串级 PID、安全停机、显示快照；集中参数配置；第三阶段快照末尾增加只读遥测诊断标志（不参与控制） |
| `other/PID` | `PID.c/.h` | `PID_Update`、`PID_Reset` | 原始位置式 PID；`PID_Reset` 为安全扩展 |
| `other/Motor` | `Motor.c/.h` | `Motor_Init`、`Motor_SetPWM`、`Motor_Stop`、**`Motor_GetAppliedPWM`（第三阶段新增）** | TB6612 方向控制、PWM 限幅、滑行停机；第三阶段记录限幅并转换后实际施加的 PWM |
| `other/PWM` | `PWM.c/.h` | `PWM_Init`、`PWM_SetCompare1` | TIM2_CH1 启动、CCR 0~100 限幅 |
| `other/Encoder` | `Encoder.c/.h` | `Encoder_Init`、`Encoder_Get` | TIM3 编码器启动、16 位无符号差值回绕 |
| `other/AD` | `AD.c/.h` | `AD_Init`、`AD_GetValue`、`AD_GetValueChecked`、`AD_IsReady`、`AD_GetErrorCount` | ADC1 校准、有界 EOC 采样、失败计数；错误不阻塞 ISR |
| `other/RP` | `RP.c/.h` | `RP_Init`、`RP_GetValue`、`RP_IsReady` | ADC2 校准、RP1~4 切换通道并采样（默认不调用） |
| `other/Key` | `Key.c/.h` | `Key_Init`、`Key_GetNum`、`Key_GetState`、`Key_Tick` | 1ms 节拍、20ms 扫描、松手瞬间产生键码 |
| `other/LED` | `LED.c/.h` | `LED_Init`、`LED_ON`、`LED_OFF`、`LED_Turn` | PC13 低电平点亮 |
| `other/OLED` | `OLED.c/.h`、`OLED_Data.c/.h` | `OLED_Init`、`OLED_Printf`、`OLED_Update` 及全部原始显示/绘图 API | 软件 I2C OLED 驱动与字模（江协原版 HAL 化） |
| `other/Serial` | `Serial.c/.h` | `Serial_Init`、`Serial_Send*`、`Serial_Printf`、`Serial_GetRxFlag/Data`、`__io_putchar` | 第一阶段 USART1 调试收发、HAL 回调、GCC printf 重定向；**第三阶段保留但不初始化**，阻塞发送不得与遥测混用 |
| `other/State` | `State.c/.h`、`State_Config.h` | `State_Init`、`State_Update1ms`、`State_GetSnapshot`、`State_IsFullyValid`、`State_Reset`、`State_CalibrateThetaZero` | 第二阶段：四维状态估计、滑动窗口/低通、盲区/异常锁存、线程安全快照；第三阶段经遥测只读发布；详见 [state.md](state.md) |
| `other/Telemetry` | `Telemetry.c/.h`、`Telemetry_Config.h` | `Telemetry_Init`、`Telemetry_Task1ms`、`Telemetry_Process`、`Telemetry_EncodeFrame`、`Telemetry_Crc16`、`Telemetry_GetDiagnostics` | **第三阶段**：协议 v1 编码/CRC、每 5ms 采集、4096B 环、非阻塞 UART IT 发送、TX 完成续发与诊断；详见 [telemetry.md](telemetry.md) |
| `other/Timer` | `Timer.c/.h` | `Timer_Init`、`HAL_TIM_PeriodElapsedCallback` | 启动 TIM1 更新中断；回调顺序 `Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()`（第三阶段） |
| `other/Common` | `Critical.h`、`FaultStop.h` | `Critical_Enter/Exit`、`Fault_SafeStop` | 短临界区、硬件异常时的直接寄存器停机 |
| `Core` | `main.c`、`gpio.c`、`tim.c`、`adc.c`、`usart.c`、`stm32f1xx_it.c` 等 | CubeMX `MX_*_Init` | 外设底层配置；`main.c` USER CODE 做模块启动与显示循环 |
| `CMakeLists.txt` | — | — | 加入 `other/` 源文件、包含路径、`_printf_float`、HEX/BIN 后处理 |
| `host`（第三阶段上位机） | 目录/文件与入口见 [host/README.md](../host/README.md) | 见 host/README.md | 只读接收 230400 遥测、协议解析/显示/CSV 记录及测试；不向 MCU 发送任何字节；依赖、启动与测试以 host/README.md 为准 |
| `tests/host` | `test_pendulum.c`、`test_state.c`、`test_telemetry.c`、`stubs/` | 主机端测试 | 验证控制状态机/PID 数学、State 状态估计与遥测协议/缓冲/发送链；不依赖硬件 |

> 原模块函数名、参数及主要语义均保留：`Motor_SetPWM(int8_t)`、`PWM_SetCompare1(uint16_t)`、`Encoder_Get()`、`AD_GetValue()`、`RP_GetValue(uint8_t)`、`Key_GetNum()`、`Key_Tick()`、`LED_*`、`OLED_*`、`Serial_*`、`PID_Update(PID_t *)`。新增接口在原名旁明确标注；第三阶段新增 `Motor_GetAppliedPWM()` 与 `Telemetry_*` API，旧 `Serial_*` API 保留但当前不初始化。

## 3. 初始化顺序（避免重复初始化）

采用“**CubeMX 配置底层外设，模块 Init 负责启动/校准/安全初值**”的两段式初始化，没有第二个 `SystemClock_Config`、没有重复 `MX_*_Init`、没有重复外设 IRQHandler。

`main()` 中 CubeMX 首先执行：

1. `HAL_Init()`
2. `SystemClock_Config()`（72MHz + ADC 12MHz）
3. `MX_GPIO_Init()` → `MX_ADC1_Init()` → `MX_ADC2_Init()` → `MX_TIM1_Init()` → `MX_TIM2_Init()` → `MX_TIM3_Init()` → `MX_USART1_UART_Init()`

然后 `USER CODE BEGIN 2` 按原工程顺序启动模块：

| 顺序 | 调用 | 实际动作 |
|---|---|---|
| 1 | `OLED_Init()` | 等待上电、释放 PB8/PB9、写 SSD1306 初始化命令、清屏 |
| 2 | `LED_Init()` | PC13 置高（熄灭） |
| 3 | `Key_Init()` | 清内部扫描/键码状态；GPIO 已由 CubeMX 配好 |
| 4 | `RP_Init()` | ADC2 校准；失败记录未就绪 |
| 5 | `Motor_Init()` | `PWM_Init()` 启动 TIM2_CH1（先 CCR=0），然后 `Motor_Stop()` |
| 6 | `Encoder_Init()` | TIM3 计数器清零并 `HAL_TIM_Encoder_Start()` |
| 7 | —（**不调用** `Serial_Init()`） | 第三阶段不再启用旧串口接收中断；USART1 底层已由 `MX_USART1_UART_Init()` 配为 230400 8N1，接收不启动 |
| 8 | `AD_Init()` | ADC1 校准并试采一次 |
| 9 | `Pendulum_Init()` | 清全局状态、PID 历史、分频计数；确保停机、LED 灭 |
| 10 | `State_Init()` | 第二阶段：计算滤波系数/常量，清零 State 历史、锁存与武装状态；不读外设 |
| 11 | `Telemetry_Init()` | 第三阶段：清空时间戳/序号/环形缓冲区/诊断计数，初始化单向遥测；不启动任何发送、不启用接收；若 DWT profile 开启则打开 CYCCNT |
| 12 | `Timer_Init()` | 清 TIM1 标志、计数器并启动更新中断 |

最后启动 TIM1，保证初始化阶段不会误触发控制。`Telemetry_Init()` 只初始化内存与（可选）DWT，首块由主循环 `Telemetry_Process()` 启动，后续由 USART1 发送完成中断链式续发；USART1 接收中断始终不启用。旧 `Serial` 未初始化，其阻塞发送不得与遥测混用。`Error_Handler()` 会先关中断并调用 `Motor_Stop()`/`LED_OFF()`；NMI/HardFault/MemManage/BusFault/UsageFault 处理函数中调用 `Fault_SafeStop()`（直接写寄存器，不依赖 HAL/栈）。

## 4. 控制时序与数据流

`Pendulum_Update1ms()` 每 1ms 执行：

1. `Key_Tick()`：20ms 分频；每 20ms 读一次 K1~K4；松手时写入 `Key_Num`。
2. `AD_GetValueChecked(&angleSample)`：
   - 成功：`Angle = angleSample`，`s_angleValid = 1`；
   - 失败：不更新 `Angle`（OLED 保留最近有效值），`s_angleValid = 0`。
3. `Encoder_Get()` → `Speed`（int16_t），`Location += Speed`（int32_t）；无论运行/停止都采样累计，与原程序一致。
4. 安全判断：若 ADC 无效或 `!(1510 < Angle < 2510)`：
   - 若正在运行，调用 `Pendulum_StopControl()`：`RunState=0`、`Motor_Stop()`、`LED_OFF()`、分频计数清零、PID 历史/积分/输出清零、角度目标回中值；**位置目标保留**；
   - 若本来停止，则每个 1ms 再调用 `Motor_Stop()`；
   - 直接返回，不执行 PID。
5. 若 `RunState == 0`：调用 `Motor_Stop()`，不执行 PID。
6. 若运行且安全：
   - **每 5ms**（`s_angleLoopCount` 0→5）：`AnglePID.Actual=Angle` → `PID_Update(&AnglePID)` → `Motor_SetPWM((int8_t)AnglePID.Out)`；
   - **每 50ms**（`s_positionLoopCount` 0→50）：`LocationPID.Actual=Location` → `PID_Update(&LocationPID)` → `AnglePID.Target = CENTER_ANGLE - LocationPID.Out`；
   - 同一拍两者都满时，**先内环、后外环**，与原程序顺序一致。

启动时两个分频计数清零：因此首次角度环在启动后 **第 5ms**，首次位置环在 **第 50ms**；启动至首个 5ms 之间电机保持停止。原程序停机后再启动时计数不清零，本移植主动清零，使启动相位确定。

### 位置目标与按键

- 主循环读取 `Key_GetNum()`：
  - K1 → `Pendulum_ToggleRun()`；
  - K2 → `Pendulum_TargetPositionStep(+408)`；
  - K3 → `Pendulum_TargetPositionStep(-408)`；
- K4 → 调用受控 `State_Reset()`：仅当 PID 停止、ADC 当前有效且摆杆位于近竖直有效窗口（`CENTER_ANGLE ±64` 码）时清除 State 锁存；否则拒绝；不启动电机/不改变 RunState/LED。
- 位置目标在临界区内做浮点累加并限幅 ±4080，保持与原程序相同的 408/圈和 10 圈上限。
- K2/K3 在停止和运行状态下都有效（与原程序一致）；停止时修改的目标会保留到下次启动。
- 运行中修改位置目标不会重置外环 PID 历史，因此位置环 Kd=4 会对目标阶跃产生原算法应有的微分响应；未改用新 PID 算法。

### 默认参数

集中在 [other/Pendulum/Pendulum_Config.h](../other/Pendulum/Pendulum_Config.h)：

| 宏 | 默认 | 说明 |
|---|---|---|
| `CENTER_ANGLE` | 2010 | 机械中值（需实物校准） |
| `CENTER_RANGE` | 500 | 中心半宽；安全区间严格开区间 `(1510, 2510)` |
| `ANGLE_PID_KP/KI/KD` | 0.28 / 0.01 / 0.36 | 角度内环 |
| `LOCATION_PID_KP/KI/KD` | 0.4 / 0 / 4 | 位置外环 |
| `PENDULUM_PID_OUT_MAX/MIN` | 100 / -100 | PID 输出限幅 |
| `PENDULUM_POSITION_TARGET_STEP` | 408 | K2/K3 步进 |
| `PENDULUM_POSITION_TARGET_LIMIT` | 4080 | 位置目标限幅 |
| `PENDULUM_CONTROL_PERIOD_MS` / `ANGLE_LOOP` / `POSITION_LOOP` | 1 / 5 / 50 | 执行周期 |
| `PENDULUM_MOTOR_PWM_MAX` | 100 | PWM 最大占空比 |
| `PENDULUM_RP_TUNE_ANGLE_LOOP` | 0 | 角度环旋钮调参，默认关 |
| `PENDULUM_RP_TUNE_POSITION_LOOP` | 0 | 位置环旋钮调参，默认关 |

两个旋钮调参宏同时为 1 会编译报错；默认均为 0，不执行 `RP_GetValue()`。

### 遥测数据流与同拍对齐（第三阶段）

- 同一次 `HAL_TIM_PeriodElapsedCallback()` 中依次执行 `Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()`；控制、安全与 PID 顺序不变。
- `Telemetry_Task1ms()` 每 5 个 1ms 节拍（5、10、15…ms）执行：在同一个短临界区内读取 `State_GetSnapshot()`、`Pendulum_GetSnapshot()` 与 `Motor_GetAppliedPWM()`，逐字段编码 42B 帧并计算 CRC，再把整帧写入 4096B 环形缓冲区。该函数**不调用任何串口 HAL、不等待**；环满时整帧丢弃、`frames_dropped++`，序号仍消耗（上位机可用序号缺口检测丢帧）。
- `pwm_applied` 是 `Motor_SetPWM()` 限幅并转换为方向脚/CCR 后真正施加的值，`Motor_Stop()` 后为 0，**不是** PID 浮点输出；`pid_state` 的 RUN/ANGLE_LOOP_UPDATED/POSITION_LOOP_UPDATED/ADC_SAMPLE_VALID 来自本拍 Pendulum 快照；`SAFETY_STOP_TRIGGERED` 为事件位，通过 Pendulum 事件计数把自上一遥测帧以来（含本拍）的保护停机保留到下一成功入队帧报告一次（非帧拍不漏报、不重复）；`valid_mask`/`status` 来自 State 同拍快照。
- 主循环每轮先调用 `Telemetry_Process()`：发送空闲时从环取最多 128B 到静态暂存，调用 `HAL_UART_Transmit_IT()` 后立即返回；USART1 发送完成回调 `HAL_UART_TxCpltCallback()` 继续链式启动下一块，不依赖主循环刷新。HAL 忙导致启动失败时回滚不丢数据并计 `tx_errors`；回调丢失时主循环在 HAL `gState==READY` 时自愈。
- USART1 参数为 230400 8N1、PA9 TX、PA10 RX 不使用；单向只读，无下行命令，接收中断不启用。协议/帧格式/字段见 [telemetry-protocol.md](telemetry-protocol.md)，吞吐、诊断、DWT 与上板清单见 [telemetry.md](telemetry.md)。

## 5. 安全状态机

```text
              ┌─────────────── 上电/复位 ───────────────┐
              ▼                                         │
        [STOPPED] ── ADC 有效 && 1510<Angle<2510 ──▶ [RUNNING]
           ▲          且 K1 松手事件                        │
           │                                                │
           ├──── K1 松手事件（正常停机） ◀─────────────────┤
           ├──── ADC 采样失败 / 超时 ◀─────────────────────┤
           ├──── 角度 ≤1510 或 ≥2510 ◀────────────────────┤
           └──── 初始化错误/硬件异常（并尽力关断） ◀───────┘
```

- **上电**：`RunState=0`，方向脚低，PWM 未启动/CCR=0，LED 灭。
- **运行条件**：K1 启动必须同时满足 ADC 已校准、最近采样有效、角度严格在中心区间内；否则保持停止。
- **越界**：边界值 1510、2510 本身也判为越界并停机，与原始 `!(Angle > 1510 && Angle < 2510)` 一致。
- **停机动作**：`Motor_Stop()`（CCR=0、AIN1=AIN2=0，滑行停机）、`LED_OFF()`、分频清零、PID 复位。
- **重启**：`PID_Reset(&AnglePID, Angle)`、`PID_Reset(&LocationPID, Location)`；`Error0=Error1=Target-Actual`，`ErrorInt=0`，`Out=0`；因此第一次 PID 更新没有旧微分冲击/旧积分残留；角度目标重置为 2010，位置目标保留。
- **停止时 OLED**：`Out` 显示为 0（因为输出已清零），`Tar` 角度为 2010；这与原程序“保留最后一次 Out”不同，是安全停机的直接结果。
- **Error_Handler**：HAL 初始化/启动失败时 `__disable_irq()`，调用 `Motor_Stop()`、`LED_OFF()`，然后死循环。
- **Fault_SafeStop**：NMI/HardFault/MemManage/BusFault/UsageFault 中直接 `TIM2->CCR1=0`、复位 AIN1/AIN2、PC13 置高。用于栈溢出/内存破坏等异常下尽量关断输出；不提供复位恢复，也不替代独立看门狗。

## 6. 中断与共享数据安全

### 6.1 中断内/外边界

- **TIM1 ISR（最高优先级）**：先执行既有控制（`Key_Tick`、ADC1 有界采样、TIM3 CNT 读取、位置累加、PID 浮点运算、PWM/方向脚/GPIO 写、状态复位），再执行 `State_Update1ms()`（只读 Pendulum 快照/Speed 做状态估计），最后执行 `Telemetry_Task1ms()`（每 5 个节拍读取同拍快照、编码 42B 帧/CRC 并**只写入 4096B 内存环**）。**没有** OLED、串口 HAL 发送、`HAL_Delay`、`HAL_ADC_PollForConversion`、`printf`；遥测不等待、不调用 `HAL_UART_Transmit*`。
- **主循环**：每轮先调用 `Telemetry_Process()`（发送空闲时从环取 ≤128B 并 `HAL_UART_Transmit_IT()` 启动，立即返回）；再处理 K1/K2/K3/K4、可选 ADC2 调参、快照显示与 OLED 软件 I2C。TIM1 可随时抢占主循环，所以这些慢操作不会延迟 1ms 控制。
- **USART1 ISR**（优先级 1）：`HAL_UART_IRQHandler` 处理发送中断（TXE/TC）；`HAL_UART_TxCpltCallback()` 仅标记发送块完成并链式调用 `Telemetry_Process()` 启动下一块。**不启用接收/错误中断**，不解析下行命令；回调不做阻塞发送/格式化。
- **SysTick**（优先级 15）：HAL 时基；不会抢占 TIM1。

### 6.2 共享变量与保护

| 数据 | 写方 | 读方 | 保护 |
|---|---|---|---|
| `Angle`、`Speed`、`Location` | TIM1 ISR | 主循环快照/启动判断、调试器 | `volatile`；主循环通过 `Pendulum_GetSnapshot()` 或临界区读取 |
| `RunState` | TIM1 ISR（越界/失效）与主循环（K1） | 主循环快照/Toggle、ISR | 主循环状态转换在临界区内；ISR 本身不可被抢占 |
| `AnglePID`、`LocationPID` | TIM1 ISR（PID 计算） | 主循环快照、K2/K3 和可选调参 | 主循环读写/复制在临界区内；ISR 内更新无须加锁 |
| 分频计数、`s_angleValid` | TIM1 ISR；启动/停止/Init 在临界区复位 | 主循环启动判断、快照 | 临界区 |
| `Key_Num` | TIM1 ISR 的 `Key_Tick` | 主循环 `Key_GetNum` | `volatile`，读取+清零临界区 |
| `Key` 扫描静态状态 | `Key_Tick`（ISR） | `Key_Init` 复位 | 初始化在 Timer 启动前；`Key_Init` 也进临界区 |
| `Serial_RxData`、`Serial_RxFlag` | 旧 Serial 接收回调（当前不启用） | 主循环 `Serial_Get*`（当前无调用） | `volatile`，读取/清零临界区 |
| ADC 状态/错误计数 | TIM1 ISR（采样）与 Init/主循环（校准/读取） | 主循环/调试 | `AD_*` 内部临界区 + `volatile` |
| OLED 显存 `OLED_DisplayBuf` | 主循环 | 主循环 | 仅主循环访问 |
| 编码器上次数值 | TIM1 ISR | ISR | 无并发；`Encoder_Init()` 在 Timer 启动前 |
| RP 状态/调参输入 | 主循环 | 主循环；PID 参数经临界区 setter 写入 | 主循环独占，setter 临界区 |
| State 内部四维状态、滤波/窗口/锁存、DWT 统计 | TIM1 ISR（`State_Update1ms`）；受控 `State_Reset`/`Calibrate` 在临界区写 | `State_GetSnapshot` 在临界区读（含 `Telemetry_Task1ms` 同拍读取）；`State_IsFullyValid` 临界区读 | 独立短临界区；State 不写 Pendulum 数据；仅供数据质量标志，不参与 PID 联锁；`State_Reset` 需停机+ADC有效+近竖直 |
| 遥测环形缓冲区、发送暂存区、`tx_busy`、帧/TX 诊断计数 | TIM1 ISR 入队；主循环 / USART1 TX 完成回调出队、启动与计数；`Telemetry_Init` 在 Timer 启动前复位 | 主循环、USART1 回调、`Telemetry_GetDiagnostics()` | 环读写/高水位/帧与 TX 计数在 `Critical_Enter/Exit` 短临界区内修改；DWT 周期字段仅由 TIM1 写入、诊断快照在临界区整体复制；发送只用 `HAL_UART_Transmit_IT`（非阻塞） |
| `s_appliedPwm`、Pendulum 遥测诊断标志 | TIM1 ISR（`Motor_SetPWM`/`Motor_Stop`、`Pendulum_Update1ms`）；`Motor_Init` 在 Timer 启动前 | `Telemetry_Task1ms` 同拍读取；调试器/快照 | `volatile`；PWM 记录位于方向脚/CCR 写入之后；标志每拍开头清零、同处 TIM1 上下文，不参与控制 |

> `AnglePID`/`LocationPID` 作为兼容/调试变量对外可见，但**主循环不要直接写/读它们**；请使用 `Pendulum_*` API。`Critical_Enter/Exit` 保存并恢复 PRIMASK，可在中断上下文嵌套调用。

### 6.3 ADC 为什么不用 `HAL_ADC_PollForConversion()`（在 ISR 中）

HAL 的 `HAL_ADC_PollForConversion()`/`HAL_ADC_Stop()` 超时判断依赖 `HAL_GetTick()`。TIM1 处于最高抢占优先级，在它的中断服务函数里 SysTick 无法递增；若 ADC 卡住，HAL 超时可能永远不成立，1ms 控制中断会永久卡死——这恰好违反实时安全要求。

因此 `AD_GetValueChecked()` 采用：

1. 先检查 ADC1 的 `ADON` 位；若 ADC 被意外关断，直接返回失败；
2. `HAL_ADC_Start()` 软件触发（ADON 已置位时不会进入 HAL 的 tick 等待分支）；
3. 直接轮询 EOC 标志，循环次数上限 `AD_CONVERSION_POLL_LIMIT = 1000`；
4. 成功：读 DR、清 STRT/EOC、恢复 HAL 句柄 `State = HAL_ADC_STATE_READY`；
5. 超时/异常：清标志、恢复 `State=READY`、增加错误计数，返回 false；**不在 ISR 内调用依赖 SysTick 的 Stop**。下一 1ms 自动重试；
6. 整个 ADC1 访问在一个短临界区内；若从主循环调用会屏蔽 TIM1 约一个转换时间（正常约 6µs）。

正常转换时间：55.5 + 12.5 = 68 ADCCLK，12MHz 下约 **5.67µs**；1000 次轮询上限远大于转换需求，同时最坏耗时有界。该上限未在实物上用示波器实测。

`AD_Init()` 在 TIM1 启动前于主循环执行，因此可使用 HAL 的 `HAL_ADCEx_Calibration_Start()`（内部依赖 SysTick 超时，但此时 SysTick 可正常递增）。校准失败则 `s_adcReady=false`，系统保持停止，不允许 K1 启动。

## 7. 编码器与位置

- TIM3 保留原始配置：TI12 双通道计数、PSC=0、ARR=65535、滤波 15、IC1 不反相、IC2 反相。
- 原程序每次读 CNT 后立即写 0，读取与清零之间可能丢失脉冲；本移植改为记录上次计数值，用无符号差值计算：

```c
uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
int16_t delta = (int16_t)(current - s_previousCounter);
s_previousCounter = current;
return delta;
```

- 这自然处理 65535→0 / 0→65535 的回绕，返回自上次调用以来的有符号增量；方向由 TIM3 极性决定，未在软件里翻转。
- 1ms 内增量应远小于 ±32767；若真实增量超过该范围（极高转速），16 位差值会歧义，见风险文档。
- `Location` 为 `volatile int32_t`，保留原始“停止时也采样累计”的行为；仅 `Pendulum_Init()` 复位。右侧 OLED `Act` 显示该累计值。

## 8. OLED、串口与主循环

### OLED

- 原 36 个函数全部保留，软件 I2C 时序/显存/显示与绘图函数未改；SCL/SDA 改用 CubeMX 标签 `OLED_SCL_*`/`OLED_SDA_*`。
- GPIO 由 `MX_GPIO_Init()` 配为开漏、初始高；`OLED_GPIO_Init()` 只做 `HAL_Delay(100)` 上电等待并释放总线，不再重复配置 GPIO/RCC。
- `OLED_Printf()` 保持原 256 字节缓冲区与原格式字符串，仅把 `vsprintf` 改为 `vsnprintf(String, sizeof(String), ...)` 防越界；超长输出会安全截断（原为溢出风险）。
- 显示布局与原程序一致：左列 Angle 的 Kp/Ki/Kd/Tar/Act/Out，右列 Location 的同类项；数值来自 `Pendulum_GetSnapshot()` 的一致快照。`Act` 仍显示 `Angle`/`Location` 原始测量值（而非 5ms/50ms 才更新的 PID.Actual），与原程序注释意图一致。
- 主循环每次 `OLED_Update()` 全屏刷新（8 页×128 字节，软件 I2C）；耗时在主循环，不影响 TIM1 中断。实际刷新周期未在硬件上测量。

### Telemetry（第三阶段）

- `Telemetry_Init()` 在 `State_Init()` 之后、`Timer_Init()` 之前初始化；1ms 回调末尾 `Telemetry_Task1ms()` 每 5ms 组帧入 4096B 环；主循环与 `HAL_UART_TxCpltCallback()` 通过 `Telemetry_Process()` 以 `HAL_UART_Transmit_IT()` 链式发送，每块 ≤128B。
- 完整帧 42B（`AA 55`、version 1、payload_len 32、seq u32 LE、payload 32B、CRC16 CCITT-FALSE 小端）；字段/位定义见 [telemetry-protocol.md](telemetry-protocol.md)。
- 环满整帧丢弃并计 `frames_dropped`（序号仍消耗）；`HAL_UART_Transmit_IT` 启动失败回滚不丢数据并计 `tx_errors`；发送完成回调丢失时主循环在 HAL `gState==READY` 时自愈。无 DMA、无动态内存、无阻塞发送；`Telemetry_GetDiagnostics()` 提供帧/环/TX 计数与 DWT 周期。
- 发送路径与 1ms 中断边界见第 4、6、12 节；上位机细节见 [host/README.md](../host/README.md)。

### Serial（第一阶段保留；第三阶段不启用）

> **第三阶段更新**：`main.c` 不调用 `Serial_Init()`；USART1 接收中断不启用、无下行解析；USART1 TX 由 `Telemetry` 独占非阻塞发送。以下为保留模块的第一阶段实现说明，**不得在遥测运行时调用其阻塞发送/`printf`**。

- 接口：`Serial_Init`、`Serial_SendByte/Array/String/Number/Printf`、`Serial_GetRxFlag/Data`；补充 `Serial_Pow` 声明与 `__io_putchar`。
- 发送：`HAL_UART_Transmit(..., 1, 100ms)` 每字节阻塞，只在主循环使用；这是第一阶段实现，第三阶段当前无 Serial 周期输出，周期发送由 `Telemetry` 提供。
- 接收：`HAL_UART_Receive_IT(&huart1, &RxByte, 1)`；`HAL_UART_RxCpltCallback` 只处理 USART1，保存字节、置位标志、重新 arm；`HAL_UART_ErrorCallback` 清 PE/FE/NE/ORE 并重新 arm。
- 不再在 `Serial.c` 定义 `USART1_IRQHandler`（由 CubeMX 生成的 `Core/Src/stm32f1xx_it.c` 调用 `HAL_UART_IRQHandler(&huart1)`），避免重复定义。
- GCC `printf` 通过 `syscalls.c` 的弱 `_write` → `__io_putchar()` → `Serial_SendByte()` 重定向；未定义 `_write` 或 Keil 的 `fputc`。`Serial_Printf` 使用 100 字节缓冲区和 `vsnprintf`，超长安全截断。
- `Serial_GetRxFlag()` 与 `Serial_GetRxData()` 是两个独立调用，中间若收到新字节会读到最新值，此窗口与原接口语义一致。

### 上位机 host（第三阶段）

- `host/` 是独立 Python 上位机：只读接收 230400 遥测、协议解析、显示、CSV 记录与测试；**不向 MCU 发送任何字节**，没有远程启动/调参入口。
- 依赖、启动命令、界面、CSV 无效值（`nan`）语义与测试结果统一见 [host/README.md](../host/README.md)；已执行 42 项 pytest（协议/模拟/CSV/Qt 线程）与离屏真实 UI 冒烟，结果记录在 [verification.md](verification.md) 6.5。

### 主循环

```text
Telemetry_Process()（非阻塞：取环 ≤128B → HAL_UART_Transmit_IT；首块由主循环启动）
Key_GetNum()
  ├ K1 → Pendulum_ToggleRun()
  ├ K2 → Pendulum_TargetPositionStep(+408)
  ├ K3 → Pendulum_TargetPositionStep(-408)
  └ K4 → State_Reset()（仅停机 + ADC有效 + 近竖直窗口；失败不清锁存/不启动电机）
（可选 RP 调参，默认不编译）
Pendulum_GetSnapshot()
OLED_Printf × 14 → OLED_Update()
```

主循环没有 LED 操作；LED 在启动/停止的临界区内即时点亮/熄灭，避免受 OLED 刷新拖延。K1 的松手事件在 20ms 按键扫描中识别，主循环读取并响应；急停的安全路径是 1ms 中断中的角度/ADC 判断，不依赖主循环。遥测首块由主循环启动，之后由 USART1 发送完成中断链式续发；主循环短暂忙于 OLED 不会中断已启动的发送链，但长时间不运行主循环（如调试暂停）可能使 4096B 环满而整帧丢弃，详见 [telemetry.md](telemetry.md) 第 9 节。

## 9. 电位器调参接口（默认关闭）

- `RP_Init()` 始终调用 ADC2 校准（保持原工程初始化语义）；默认不读取旋钮。
- 打开 `PENDULUM_RP_TUNE_ANGLE_LOOP=1` 时，主循环每次迭代读 RP1/2/3 并调用 `Pendulum_SetAngleTunings()`；打开位置环宏时同理，Kd 乘 9。
- 调参值通过短临界区写入 PID 结构体；旋钮 ADC 采样（`HAL_ADC_PollForConversion(10ms)`）只在主循环（非中断）进行，超时/非法通道返回 0 并恢复 ADC 状态。
- 不使用 RP4；与原程序相同。默认基准不要启用此功能。

## 10. 错误处理与主机端测试

- `AD_Init()` 校准失败：系统可显示但保持停止；`AD_GetValueChecked()` 持续失败，K1 无法启动。
- `AD_GetValueChecked()` 运行期失败：当拍立即停机；`AD_GetErrorCount()` 可诊断，OLED 未新增故障页（保持原布局）。
- `PWM_Init()`、`Encoder_Init()`、`Timer_Init()` 启动失败进入 `Error_Handler()`；`Error_Handler()` 停电机、灭 LED、关中断。
- `RP_Init()` 校准失败只影响可选调参（`RP_GetValue` 返回 0）。
- 旧 `Serial_Init()` 当前不调用；若手动启用，其接收启动失败被忽略，发送超时忽略返回值，保留无返回值 API。旧 Serial 不参与控制，也不得与遥测混用。
- 遥测：环满整帧丢弃并计 `frames_dropped`（序号仍消耗）；`HAL_UART_Transmit_IT` 启动失败回滚不丢数据并计 `tx_errors`；发送完成回调丢失时主循环在 HAL READY 时自愈。遥测不改变控制/安全状态，诊断通过 `Telemetry_GetDiagnostics()` 读取。
- 主机回归测试覆盖控制状态机、PID 数学、State 与遥测协议/环/发送链（三套合计 944 项），详见 [tests/host/README.md](../tests/host/README.md)；Python 上位机测试（42 passed + 离屏 UI 冒烟）见 [host/README.md](../host/README.md)。主机测试不能替代硬件外设/电气验证。

## 11. 第二阶段：State 状态采集集成

- `State_Update1ms()` 接在 `Pendulum_Update1ms()` **之后**、同一个 TIM1 1ms 回调中；不改变 5ms/50ms 分频、PID 顺序、电机输出或 OLED。State 统计/锁存失败不会自动停电机，仍由原 `Pendulum` 安全逻辑负责；上层采集必须检查 `valid_mask/status`。
- 状态向量、公式、盲区/武装/包络/跳变/尖峰/间隙处理、参数标定、DWT 计时与修改清单详见 [state.md](state.md)。
- 接入后的 TIM1 总 ISR 时长会增加（粗略估算 State 约 20–40µs，需 DWT 实测）；由于控制先执行，5/50ms 本拍控制计算不受 State 影响，但必须保证 ISR 总时长 <1ms。
- 新增测试 `test_state.c`（243 项）与 `test_pendulum.c`（150 项），第二阶段合计 393 项；第三阶段在回调末尾增加 `Telemetry_Task1ms()` 并新增 `test_telemetry.c`（551 项），三套合计 **944 项、0 失败**；详见 [tests/host/README.md](../tests/host/README.md) 与 [verification.md](verification.md)。

## 12. 第三阶段：遥测与上位机集成

- 新增 `other/Telemetry/`（`Telemetry.c/.h`、`Telemetry_Config.h`）与 `host/`；修改 `other/Motor/Motor.c/.h`（实际 PWM 记录与只读查询）、`other/Pendulum/Pendulum.c/.h`（快照只读诊断标志）、`other/Timer/Timer.c`（1ms 回调末尾遥测）、`Core/Src/main.c`（`Telemetry_Init`/`Telemetry_Process`，移除 `Serial_Init` 调用）、`Core/Src/usart.c` 与 `daolibai.ioc`（USART1 230400）、`CMakeLists.txt`（源文件/包含路径）、`tests/host/test_telemetry.c` 等。
- 初始化：`… → Pendulum_Init() → State_Init() → Telemetry_Init() → Timer_Init()`；主循环每轮先 `Telemetry_Process()`。1ms 回调：`Pendulum_Update1ms() → State_Update1ms() → Telemetry_Task1ms()`；USART1 中断只服务 TX 完成/续发链（TXE/TC），不启用接收/错误中断。
- 约束：PID 参数/算法/安全保护、1ms/5ms/50ms 周期与 OLED 未改；1ms 中断不调用串口发送；旧 Serial 保留但不启用，阻塞发送不得与遥测混用；单向遥测无下行命令/重传，不是控制安全通道。
- 构建/测试：Release 35,476B Flash / 11,912B RAM（54.13% / 58.16%）；Debug 49,388B / 11,928B（75.36% / 58.24%）；C 主机测试 150+243+551=**944 项、0 失败**；上位机 42 项 pytest + 离屏 UI 冒烟通过（见 [host/README.md](../host/README.md)）；`firmware/` 已更新为第三阶段最终镜像。**本环境无开发板，第三阶段实物串口/200Hz/DWT/长时间稳定性未验证**；详见 [telemetry.md](telemetry.md) 第 6、8 节与 [verification.md](verification.md)。
