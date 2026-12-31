# 第三阶段：STM32 串口遥测与 Python 上位机

本阶段在**不修改 PID 参数/算法、安全保护、1ms/5ms/50ms 控制周期和 OLED 界面**
的前提下，增加 USART1 单向遥测发送和独立的上位机监测/记录程序。

- 线上协议（唯一依据）：[telemetry-protocol.md](telemetry-protocol.md)
- 上位机依赖、启动、界面、CSV 与测试：[host/README.md](../host/README.md)
- 本文档：下位机实现、吞吐/缓冲/诊断、编译与验证记录、上板检查清单、风险

> **验证状态**：代码、Release/Debug 固件编译、C 主机测试与 Python 主机测试均已执行；
> **本环境无开发板，第三阶段实物串口/200Hz/DWT 耗时尚未实测**。详见第 6、8 节。

## 1. 范围与安全边界

| 项目 | 本阶段处理 |
|---|---|
| PID 参数/算法/限幅 | **未修改**；角度环 5ms、位置环 50ms、1ms 控制节拍保持不变 |
| 安全保护 | **未修改**；ADC 失败/角度越界保护停机、PWM/CCR 双重限幅、异常停机均保留 |
| OLED 界面 | **未修改**；仍由主循环刷新原内容 |
| USART1 | 改为 **230400 8N1、仅发送**；接收中断不启用，不解析任何下行数据 |
| 新增下行控制/调参通道 | **不提供**；上位机不发送数据，固件无启动/电机/PID 调参命令 |
| 强化学习训练 | **不添加** |
| 新增模块 | `other/Telemetry/`（协议编码+定时入队+非阻塞发送+诊断）、`host/`（上位机） |
| 对既有模块的小改动 | `Motor` 记录实际施加PWM；`Pendulum` 快照增加遥测用更新标志；`Timer` 末尾调用遥测；`main` 初始化/轮询遥测并移除旧 `Serial_Init()` |

## 2. 下位机数据流

```text
TIM1 更新中断（1ms，优先级 0）
  └─ HAL_TIM_PeriodElapsedCallback()
       ├─ Pendulum_Update1ms()    原控制：采样/安全/PID/实际写电机
       ├─ State_Update1ms()       四维状态、valid_mask、status
       └─ Telemetry_Task1ms()     每 5 个节拍：同拍快照 → 编码+CRC → 入环（仅内存）

主循环（每轮至少一次）
  └─ Telemetry_Process()
       └─ 若发送空闲：从环取 ≤128B → HAL_UART_Transmit_IT()（立即返回）

USART1 中断（优先级 1）
  └─ HAL_UART_IRQHandler(&huart1)
       ├─ 发送字节/TXE 处理（HAL）
       └─ HAL_UART_TxCpltCallback()
            └─ 标记上一块完成 → Telemetry_Process() 链式续发
```

### 2.1 同帧对齐

`Telemetry_Task1ms()` 在控制与 State 更新之后、在同一个 TIM1 中断内执行，且仅当
`1ms 节拍计数 % 5 == 0` 时采集。采集时在一个短临界区内读取：

1. `State_GetSnapshot()`：`theta/theta_dot/alpha/alpha_dot`、`valid_mask`、`status`；
2. `Pendulum_GetSnapshot()`：原始 ADC（最近有效码）、编码器累计、运行态、
   本拍 ADC 是否有效、本拍角度环/位置环是否更新、自上一遥测帧以来是否发生保护停机；
3. `Motor_GetAppliedPWM()`：电机驱动实际生效的有符号 PWM。

因此一帧里的四维状态、原始传感器量和实际控制输入对应**同一控制拍**；
`pwm_applied` 不是 PID 浮点输出，而是 `Motor_SetPWM()` 限幅并转换为方向脚/CCR 后
记录的值（`Motor_Stop()` 后为 0）。`pid_state` 的 `ANGLE_LOOP_UPDATED` 位标出本帧
是否恰好刚更新角度环/PWM，便于核对 5ms 控制相位。

遥测只读这些量，不重新触发 ADC/编码器，不写 PID/State/Motor；首帧固定在第 5ms 产生，
此后每 5ms 一帧，帧内 `timestamp_ms` 取该 1ms 节拍时间。

### 2.2 实际 PWM 跟踪（Motor）

`other/Motor/Motor.c` 增加 `static volatile int8_t s_appliedPwm`：

- `Motor_SetPWM()`：完成原有限幅后，按原逻辑写方向脚与 CCR，再记录最终 PWM；
- `Motor_Stop()`：清 CCR、双方向脚拉低后记录 0；
- `Motor_GetAppliedPWM()`：返回该值（符号扩展到 `int16_t`）。

候选 PWM 经 `(int8_t)AnglePID.Out`、`Motor_SetPWM` 限制到 −100..100、`PWM_SetCompare1`
再限 0..100 后才记录，记录点位于所有限幅/转换之后。原电机安全逻辑未改动。

### 2.3 Pendulum 诊断标志（不改控制行为）

`Pendulum_Snapshot_t` 末尾新增三个只读诊断标志与一个事件计数器：

| 字段 | 置位条件 |
|---|---|
| `angleLoopUpdated` | 本 1ms 执行了角度内环 PID 并调用 `Motor_SetPWM()` |
| `positionLoopUpdated` | 本 1ms 执行了位置外环 PID |
| `safetyStopTriggered` | 本 1ms 因 ADC 失败/角度越出安全开区间，从运行态触发保护停机 |
| `safetyStopCount` | 自 `Pendulum_Init()` 起上述保护停机的累计次数（uint32 回绕），只增不减 |

前三个标志每拍开头清零；`safetyStopCount` 在每次保护停机时递增，供遥测把落在两个
5ms 帧之间的保护停机事件保留到下一成功入队的帧报告一次（同一帧间隔内多次只报告一次，
报告后自动清除，不是永久锁存；K1 手动停机不计数）。这些字段只写内存、不参与控制判断，
也不改变任何分支条件；
原有 `test_pendulum`（150 项）与 `test_state`（243 项）回归全部通过。

### 2.4 串口初始化与旧 Serial 模块

- `daolibai.ioc` 与 `Core/Src/usart.c` 中 USART1 波特率改为 **230400**，其余保持
  8N1、无流控、PA9 TX / PA10 RX、USART1 中断优先级 1。
- `main.c` 在 `State_Init()` 之后、`Timer_Init()` 之前调用 `Telemetry_Init()`；
  不再调用 `Serial_Init()`，因此 USART1 的 RXNE/PE/ERR 接收中断不启用，固件不会
  解析任何上位机下行字节。
- 旧 `other/Serial/` 文件保留（兼容历史 API/后续台架调试），但**不属于遥测路径**；
  其发送函数为阻塞式 `HAL_UART_Transmit`，禁止与遥测同时调用。本阶段代码无任何
  `Serial_*`/`printf` 调用，`main` 只调用 `Telemetry_Process()`。
- 主循环仍在每次迭代刷新 OLED 并轮询按键；`Telemetry_Process()` 在每轮开头调用，
  首块由主循环启动，后续块由 USART1 发送完成中断链式续发，不依赖主循环刷新频率。

## 3. 非阻塞发送、环形缓冲区与恢复

实现见 [other/Telemetry/Telemetry.c](../other/Telemetry/Telemetry.c) 与
[Telemetry_Config.h](../other/Telemetry/Telemetry_Config.h)，协议与字段见
[telemetry-protocol.md](telemetry-protocol.md)。

### 3.1 关键约束

| 项目 | 实现 |
|---|---|
| 1ms 中断内 | 仅节拍计数、每 5ms 组帧/CRC/整帧入环；**不调用 HAL 串口 API、不等待** |
| 环形缓冲区 | 固定 4096B（`TELEMETRY_RING_BUFFER_SIZE`），约 97 帧/485ms；只存完整帧 |
| 溢出策略 | 空间不足**丢整个新帧**，`frames_dropped++`，序号仍消耗 → 上位机可检测缺口 |
| 取块 | 每块最多 128B（`TELEMETRY_TX_CHUNK_BYTES`）到静态暂存区，再 `HAL_UART_Transmit_IT` |
| 取消/阻塞 | 无动态内存、无阻塞发送、无 `HAL_Delay`；HAL 忙时启动失败不消费数据，下次重试 |
| 续发 | `HAL_UART_TxCpltCallback` 清 busy/计数后立即链式调用 `Telemetry_Process()` |
| 回调丢失自愈 | 若主循环发现 `tx_busy` 且 HAL `gState == READY`，补记上一块完成后继续 |
| 并发保护 | 环形读写/高水位、诊断计数、发送状态均在 `Critical_Enter()` 短临界区内修改 |
| 内核占用 | 仅静态 RAM；源码不链接阻塞 `HAL_UART_Transmit` 到遥测路径 |

`Telemetry_Process()` 允许在主循环与 USART1 发送完成回调中调用；**禁止**在 TIM1
中断中调用。HAL 的 USART1 句柄上的 TX 仅由本模块使用（旧 Serial/printf 不启用）。

### 3.2 为什么暂不使用 DMA

200Hz 帧率下发送 42B 帧约每 5ms 触发一次，主循环+TX 完成中断的 IT 链已足够：
单帧 420 bit 在线路上约 1.82ms，HAL 中断方式仅按字节产生 TXE 中断（约 11.5k 次/s，
72MHz 下开销有限），实现简单、无需额外 DMA 通道/IRQ 配置及与 CubeMX 重新生成的协调。
本阶段优先采用“非阻塞 IT + 固定环形缓冲区”；若实测中断开销或主循环停顿成为瓶颈，
可在后续版本改为 USART1 TX DMA，协议与上层无需变化。此为设计选择，不是对 DMA
性能的实测比较。

### 3.3 吞吐量核算

| 项目 | 数值 |
|---|---:|
| 帧长 | 42 B |
| 帧率 | 200 帧/s |
| 应用数据率 | 8,400 B/s |
| 230400 8N1 线路容量（10 bit/B） | 23,040 B/s |
| 单帧线路时间 | 420 bit / 230,400 = 1.823 ms |
| 链路占用 | 8,400 / 23,040 ≈ **36.5%**（每 5ms 发送 1.82ms，空闲约 3.18ms） |
| 4096B 环容量 | 97 完整帧 = 485 ms 数据 |
| 最大 TX 暂存块 | 128 B ≈ 5.56 ms 线路时间 |

USART1 在 72MHz 下由 HAL 选择 BRR ≈ 19.5（实际约 230.8kbaud，标称误差约 +0.16%），
USB-TTL 与接收端能正常容忍；待实物验证。若以后调高帧率或扩大帧长，必须重新计算
链路占用与环容量。

## 4. 诊断：中断耗时、缓冲区、丢帧

`Telemetry_GetDiagnostics(Telemetry_Diagnostics_t *diag)` 在短临界区内复制统计：

| 字段 | 含义 |
|---|---|
| `frames_captured` | 到达 5ms 节拍、尝试生成的帧数（含被丢弃） |
| `frames_queued` | 成功写入环的整帧数 |
| `frames_dropped` | 因环空间不足丢弃的整帧数 |
| `tx_chunks` / `bytes_transmitted` | 已完成发送块数/字节数 |
| `tx_errors` | `HAL_UART_Transmit_IT` 启动失败次数（数据回滚重试） |
| `last_seq` / `last_timestamp_ms` | 最近生成帧的序号/时间戳 |
| `ring_capacity` / `ring_used` / `ring_high_watermark` | 环容量/当前占用/历史最大占用 |
| `task_cycles_last` / `task_cycles_max` | 每次 `Telemetry_Task1ms()` 的 DWT 周期数（默认开启 profile） |
| `tx_busy` / `initialized` | 发送忙/初始化状态 |

- 默认 `TELEMETRY_TIMING_PROFILE_ENABLE=1`：在 `Telemetry_Init()` 打开 DWT CYCCNT，
  在 `Telemetry_Task1ms()` 首尾读取周期计数并更新 last/max。它覆盖整个 1ms 任务调用
  （含未组帧的节拍）；最大值通常来自组帧节拍。若不需要测量，可在配置中置 0，
  两个字段恒为 0。
- 读取方式：Debug 构建 + SWD/GDB 在断点处调用 `Telemetry_GetDiagnostics(&diag)`，
  或启动后暂停查看；也可在后续调试代码中调用。接口不占用协议帧、不改变控制。
- 主机侧另可观察序号缺口、接收频率、CRC/格式错误、源重启；固件环溢出表现为
  **连续的序号缺口**（`frames_dropped`），与线路 CRC 错误不同。
- 主机测试验证：环满 100 帧时入队 97、丢弃 3，`ring_high_watermark=4074`；
  HAL_BUSY 一次后重试不丢数据；回调丢失自愈；环回绕后继续发送。DWT 周期数为实际
  硬件数据，本环境无法读取，**未实测**。
- 中断预算：协议层每 5ms 做一次 38B 的逐位 CRC 和字段序列化，其余 4/5 的 1ms 节拍
  只有计数和 DWT 读写。CRC 为位运算实现（非查表）；具体周期数/微秒数待实物 DWT
  读取。验收时应确认新增开销未破坏 5ms/50ms 控制与倒立稳定性；如开销不可接受，
  可改用半字节查表 CRC 或降低发送频率（需同步协议/上位机配置说明，版本保持 v1
  时上位机无需改解析）。

## 5. 文件修改清单

| 文件 | 修改 |
|---|---|
| `other/Telemetry/Telemetry.h/.c` | 新增：协议编码、CRC、5ms 采集、环形缓冲、非阻塞 IT 发送、诊断、TX 完成回调 |
| `other/Telemetry/Telemetry_Config.h` | 新增：帧周期、环大小、TX 块大小、DWT profile 开关 |
| `other/Motor/Motor.c/.h` | 记录限幅/转换后实际 PWM，提供只读 `Motor_GetAppliedPWM()` |
| `other/Pendulum/Pendulum.c/.h` | 快照新增角度/位置环更新与保护停机标志（只读诊断，不改控制） |
| `other/Timer/Timer.c` | 1ms 回调顺序：Pendulum → State → Telemetry |
| `Core/Src/main.c` | 包含/初始化/主循环调用遥测；移除旧 `Serial_Init()`；更新注释 |
| `Core/Src/usart.c`、`daolibai.ioc` | USART1 波特率 9600 → 230400；其余不变 |
| `CMakeLists.txt` | 加入 `other/Telemetry/Telemetry.c` 与 include 路径 |
| `other/Serial/Serial.c/.h` | 更新注释：第三阶段保留但不启用，禁止与遥测混用阻塞发送 |
| `.gitignore` | 忽略 `.venv`、Python 缓存、`host/recordings`、遥测测试产物等 |
| `tests/host/test_telemetry.c`、`tests/host/stubs/*` | 新增：遥测 C 主机回归与 UART IT 桩 |
| `host/**` | 新增：协议解析、模拟源、串口接收、CSV、PySide6 上位机及测试 |
| `docs/*`、`README.md`、`firmware/*` | 协议/启动/测试/编译/风险文档与最终镜像更新 |

## 6. 构建与测试结果（本环境实测）

工具：STM32CubeCLT 1.18.0（arm-none-eabi-gcc 13.3.1、CMake 3.28.1、Ninja 1.11.1），
TCC 0.9.27 x86_64（主机 C 测试），Python 3.14.4 + 最新 PySide6/PyQtGraph/PySerial。

### 6.1 固件编译

| 构建 | 结果 | Flash | RAM |
|---|---|---|---|
| Release（`-Os -g0`） | 通过，0 警告/0 错误 | **35,476 B / 65,536 B（54.13%）** | **11,912 B / 20,480 B（58.16%）** |
| Debug（`-O0 -g3`） | 通过，0 警告/0 错误 | **49,388 B / 65,536 B（75.36%）** | **11,928 B / 20,480 B（58.24%）** |

与第二阶段 Release（Flash 33,924 B / RAM 7,584 B）相比增加约 1,552 B Flash、
4,328 B RAM，主要来自 4096B 环形缓冲区、128B 暂存区和遥测/诊断代码；RAM 仍含
4KB 栈 + 1KB 堆。新增符号存在于 ELF：`Telemetry_Init/Task1ms/Process/EncodeFrame/
Crc16/GetDiagnostics`、`HAL_UART_TxCpltCallback`、`Motor_GetAppliedPWM`。

### 6.2 C 主机回归（TCC，真实 Pendulum/PID/State/Telemetry + 桩）

| 测试 | 检查数 | 结果 |
|---|---:|---|
| `tests/host/test_pendulum.c` | 150 | 0 失败 |
| `tests/host/test_state.c` | 243 | 0 失败 |
| `tests/host/test_telemetry.c`（新增） | 551 | 0 失败 |
| **合计** | **944** | **0 失败** |

`test_telemetry` 覆盖：CRC 标准值 `0x29B1`、协议文档黄金帧逐字节、字段类型/小端、
容量与空指针、5ms 周期与首帧 5ms、序号/时间戳、同拍快照（四维状态/ADC/编码器/PWM）、
角度环与位置环更新标志、PID 实际 PWM −26、帧拍与非帧拍保护停机事件（报告一次/不重复）、
ADC 失败原始码语义、环满整帧
丢弃/高水位、环回绕、32 块链式发送、HAL_BUSY 回滚重试、外部占用 HAL 不消费数据、
回调丢失自愈、诊断与重新 Init 清空。构建命令与详细清单见
[tests/host/README.md](../tests/host/README.md)。测试不覆盖真实 USART 电气/时序、
HAL 中断响应、真实 Motor GPIO/CCR（由固件编译与代码审查确认）和 DWT 实物读数。

### 6.3 Python 协议/记录/界面测试

工具：Windows 11 / Python 3.14.4，PySide6 6.12.1、pyqtgraph 0.14.0、PySerial 3.5、
NumPy 2.6.0、pytest 9.2.0。

| 测试 | 结果 |
|---|---|
| pytest：`test_protocol.py`、`test_simulator.py`、`test_recorder.py`、`test_worker.py` | **42 passed**，退出码 0 |
| `host/tests/ui_smoke.py`（离屏真实 UI：模拟→记录→故障→导出→关闭） | **UI SMOKE PASS**，退出码 0 |
| C 主机回归（150 + 243 + 551） | **944 项，0 失败** |

覆盖：协议 CRC/黄金向量/分片/粘包/重同步/缺口/回绕/重启；模拟源经真实编码→同一解析器
（含精确故障计数）；CSV 28 列与逐通道 `nan`/`reserved`/精度/流式与导出；假串口只读
接收/打开失败/零写入、记录线程排空与错误路径、导出线程；离屏界面正常/故障截图、
记录 CSV 校验、断开后导出 `nan` 校验与干净关闭。截图存于
[docs/images/telemetry-host-normal.png](images/telemetry-host-normal.png) 与
[faults](images/telemetry-host-faults.png)。命令、详情与限制见
[host/README.md](../host/README.md)。**没有真实 USB-TTL/STM32 串口联调，也未经长时间
实机验证**；假串口测试只验证代码路径，不替代电气/驱动/波特率实测。

## 7. 启动方法（摘要）

下位机：

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.18.0\Ninja\bin;C:\ST\STM32CubeCLT_1.18.0\CMake\bin;" + $env:Path
cmake --preset Release
cmake --build --preset Release
```

烧录 `firmware/daolibai.hex`（0x08000000）。USB-TTL 接线：模块 RXD ← STM32 PA9，
GND ↔ GND；**不要**把模块 TX 接到 PA10（本阶段不使用 RX，且无下行命令）。模块 IO
电平必须 3.3V。串口参数 230400 8N1，无流控。

上位机（详见 [host/README.md](../host/README.md)）：

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r host/requirements.txt
.\.venv\Scripts\python host/main.py
```

先在数据源中选择“模拟数据”验证界面/记录，再选择对应 COM 口连接；打开记录前确认
CSV 路径。上位机只接收，不向 MCU 发送任何字节。

## 8. 上板验证清单（待执行）

> 本环境无开发板。以下是建议的验收顺序，**不是已完成结果**。涉及电机/摆杆时按
> [hardware-test.md](hardware-test.md) 限流并准备好急停；先不接电机或脱开摆杆调通串口。

1. **仅串口/上电检查**：烧录 Release 固件，USB-TTL 只接 PA9/GND/3.3V，串口助手用
   230400 8N1 观察；应看到持续二进制帧（可用上位机模拟/解析）。PA9 空闲高电平。
2. **主机连接**：打开上位机，选择 COM 口（230400 固定），连接；确认约 200Hz 接收
   频率、成功帧计数持续增长、CRC/格式错误/丢帧保持 0、序号连续；不做任何发送。
3. **数据语义**：静止/手动缓慢摆动摆杆，核对 theta/alpha 符号、单位与 State 文档
   一致；观察 `alpha` 近竖直武装、盲区锁存、K4 恢复后的 valid/status 变化；
   `ADC_SAMPLE_INVALID`、`ALPHA_*_LATCHED` 等状态在 UI 与 CSV 中正确显示。
4. **PID/PWM**：限流条件下 K1 启动，确认 `PID_RUNNING`、角度环每 5ms 更新标志、
`pwm_applied` 与电机方向/占空比一致（可用示波器看 PA0）；保护停机（无论发生在哪一
1ms 拍）后下一遥测帧 `SAFETY_STOP_TRIGGERED=1`（事件位只报告一次，之后自动清除）、
`pwm_applied=0`；随后 `PID_RUNNING=0`。注意 bit4 报告的是“自上一帧以来发生过”，
不是当前仍处于停机态或精确发生拍；当前运行态看 `PID_RUNNING`。
5. **记录/导出**：开始记录运行数分钟，停止后用 Python/Excel 打开 CSV，核对行数≈
   200×秒数、序号、STM32 时间戳、`nan` 无效标记和状态列；导出当前会话文件再核对。
   断开 USB-TTL 再重连，确认主机重同步/统计与序号重启处理正常。
6. **中断耗时/稳定性**：用 Debug 构建 + SWD 在稳定运行前后读取
   `Telemetry_GetDiagnostics()` 的 `task_cycles_last/max`、`frames_dropped`、
   `ring_high_watermark`、`tx_errors`；记录 72MHz 下周期数并换算 µs。观察长时间
   （建议 ≥30 分钟）倒立稳定性、串口连续性和 OLED 刷新是否受影响。
7. **环溢出/故障路径**：正常路径应无丢帧；`test_telemetry` 已覆盖环满/TX 忙/回调丢失。
   实物上若出现丢帧，先查序号缺口是否连续、`ring_high_watermark` 是否触顶，再评估
   主循环 OLED 停顿或 USB-TTL 接收端阻塞；不修改控制周期来“解决”串口问题。

## 9. 已知风险与限制

1. **尚未上板验证**：真实 USART1 230400 时序、HAL IT 链式续发、DWT 耗时、长时间
   200Hz 无丢帧、OLED 主循环停顿对 4096B 环的余量均需实物确认。
2. **环容量余量 485ms**：若 OLED 刷新/调试暂停导致主循环长时间不启动发送，可能
   整帧丢弃；此时是数据丢失而非控制异常，序号缺口可诊断，`frames_dropped`/高水位
   可定位。发送完成中断链一旦启动，主循环短暂忙不会中断续发。
3. **中断开销未实测**：每 5ms 的组帧+CRC 为额外开销；虽然主机测试验证逻辑正确，
   必须按第 8 步确认 1ms/5ms/50ms 控制与倒立性能未被影响。若需要，可降低遥测频率或
   优化 CRC（需更新协议/上位机配置说明）。
4. **DWT 假设**：默认 profile 使用 Cortex-M3 DWT；若调试器/工具链占用 DWT 或
   CYCCNT 不可用，可将 `TELEMETRY_TIMING_PROFILE_ENABLE` 置 0（遥测数据不受影响）。
5. **旧 Serial/printf 不可混用**：本阶段不初始化 RX、不调用 Serial。若后续恢复旧
   调试发送，必须先关闭/让出遥测的 USART1 TX，否则 HAL 句柄冲突且阻塞发送会破坏
   实时性；当前代码无此调用路径。
6. **协议为单向监测**：没有下行命令、没有 MCU 确认/重传；丢帧由序号缺口检测，不做
   应用层重传（200Hz 监测不需要）。上位机只读，不提供远程启停/调参。
7. **浮点/无效语义**：`valid_mask=0` 的通道不可用；`adc_raw` 在 ADC 本拍失败时保持
   上一有效码；CSV 用 `nan` 标记无效值，分析时必须以 valid/status 列为准。
8. **保护停机事件位是“报告一次”而非永久锁存**：`pid_state` 的
   `SAFETY_STOP_TRIGGERED` 通过 Pendulum 事件计数器保留，任意 1ms 拍的保护停机都会在
   下一成功入队的遥测帧报告一次（若该帧因环满被丢则顺延），同一帧间隔内多次保护停机
   只报一次，报告后自动清除。主机可据此发现未报告的保护停机，但不能用它确定精确发生
   时刻或判断当前是否仍处于保护停机后的停机态；当前运行态看 `PID_RUNNING`，持续/锁存
   原因看 `status`/`valid_mask`。K1 手动停机不置 bit4。
9. **旧文档历史口径**：`docs/` 中第一/二阶段记录描述的是当时基线（9600、无遥测），
   与第三阶段不同的地方以本阶段文档和根 README 为准。
