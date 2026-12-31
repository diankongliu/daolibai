# 江协科技 15-倒立摆 STM32 HAL 工程（PID + State + 200Hz 遥测/上位机）

将江协科技“15-倒立摆”标准外设库（StdPeriph）工程移植到 **STM32F103C8T6 + STM32CubeMX + HAL**，保留原有串级位置式 PID 控制基准，并在其上完成：

1. **第一阶段**：HAL 外设/PID 移植，用户实物验证可稳定倒立（`CENTER_ANGLE=2010`）；
2. **第二阶段**：四维状态采集模块 `State`（theta/theta_dot/alpha/alpha_dot、有效性与异常锁存/受控恢复）；
3. **第三阶段（本阶段）**：USART1 200Hz 二进制遥测下位机 + PySide6/PyQtGraph/PySerial 上位机（实时监测、CRC/丢帧统计、CSV 记录/导出、模拟调试模式）。

> **进度与验证边界**：第三阶段代码、Release/Debug 编译、C 主机回归（944 项）、Python 单元/线程测试（42 项）和离屏真实 UI 冒烟均已通过；**本环境没有开发板，第三阶段遥测串口/200Hz/DWT 耗时/长时间稳定性尚未实物验证**，第二阶段 `State` 同样未实物验证。首次上板请按 [docs/telemetry.md](docs/telemetry.md) 第 8 节和 [docs/hardware-test.md](docs/hardware-test.md) 限流、先调串口再接电机。
>
> **安全边界**：`State` 有效位不是电机安全联锁；进入盲区/数据失效时上层（上位机/记录分析）必须停止采集并保留硬件急停。本阶段上位机**只读监测与记录**，不开放远程启动、电机控制、PID 调参或固件升级指令；USART1 不启用接收中断、不解析下行数据。
>
> 仓库：<https://github.com/diankongliu/daolibai>（`main` 分支，含第一至第三阶段提交）；原始标准库工程完整保留在 [reference/15-倒立摆](reference/15-倒立摆)。

## 1. 当前状态

| 项目 | 状态 |
|---|---|
| HAL 工程与 `.ioc` 配置 | 完成；第三阶段 USART1 改为 230400 8N1；未重跑 CubeMX CLI（文本一致性核对，见 build.md） |
| 第一阶段：外设/PID/OLED/按键/安全保护 | 完成并已由用户实物验证稳定倒立（中值 2010） |
| 第二阶段：State 四维状态模块 | 完成代码、编译与主机回归（243 项）；**未实物验证** |
| 第三阶段：STM32 遥测（`other/Telemetry`） | 完成；200Hz/42B 协议、实际 PWM、环形缓冲、非阻塞 IT 发送、诊断；编译 0 警告 |
| 第三阶段：Python 上位机（`host/`） | 完成；串口/模拟源、四维/PWM 波形、状态/异常、统计、CSV 流式记录/导出、离屏 UI 冒烟 |
| Release / Debug 编译 | **通过，0 警告、0 错误**；Flash 35,476 B（54.13%）/ RAM 11,912 B（58.16%）（Release） |
| C 主机回归测试 | **944 项，0 失败**：150 控制 + 243 State + 551 遥测 |
| Python 测试 | **42 passed**（协议/模拟/CSV/Qt 线程）+ 离屏 UI 冒烟 PASS |
| 协议/启动/测试文档 | 已提供：[协议](docs/telemetry-protocol.md)、[遥测设计](docs/telemetry.md)、[上位机说明](host/README.md)、[编译测试](docs/build.md) |
| 固件镜像 | `firmware/` 已更新为第三阶段 Release 镜像并附 SHA-256 |
| 实物/上板测试 | 第一阶段已确认；**第二阶段 State 与第三阶段遥测均未实物验证**（见风险） |

## 2. 第三阶段新增内容

### 2.1 STM32 下位机

- **USART1**：PA9 TX / PA10 RX，**230400 8N1**、无流控、**仅发送**；`main.c` 不再调用旧 `Serial_Init()`，RXNE/错误中断不启用，无任何下行命令。旧 `Serial` 调试模块保留但不初始化，其阻塞发送禁止与遥测混用。
- **`other/Telemetry/`**：
  - TIM1 1ms 中断回调顺序：`Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()`；
  - 每 **5ms** 采一帧（**200Hz**），**42 字节**固定帧：magic `AA 55`、version `1`、payload_len `32`、seq u32 LE、32B 数据区、CRC-16/CCITT-FALSE（覆盖偏移 2..39，小端）；
  - 数据区：`timestamp_ms`、`theta`、`theta_dot`、`alpha`、`alpha_dot`（IEEE-754 float32 LE）、`pwm_applied`(i16)、`adc_raw`(u16)、`encoder_total`(i32)、`pid_state`、`valid_mask`、`status`、`reserved`（u8）；逐字段手工序列化，**不发送 C 结构体/填充字节**；
  - **同拍对齐**：在同一短临界区读取 State 快照、Pendulum 原始 ADC/编码器/控制状态和 `Motor_GetAppliedPWM()`；状态计算在控制之后，状态与实际控制输入对应同一 1ms 拍；
  - **实际 PWM**：`Motor_SetPWM()` 限幅并转换为方向脚/CCR 后记录最终值，`Motor_Stop()` 记录 0；`pwm_applied` 记录实际施加值而非 PID 浮点输出；
  - **非阻塞发送**：1ms 中断里只把整帧复制进 **4096B 固定环形缓冲区**（约 97 帧/485ms；满则整帧丢弃并计 `frames_dropped`，序号仍消耗），绝不调用阻塞串口函数；主循环/发送完成回调通过 `Telemetry_Process()` 以 `HAL_UART_Transmit_IT` 发送至多 128B 静态暂存块并链式续发；HAL_BUSY 回滚重试、回调丢失自愈；
  - **诊断**：`Telemetry_GetDiagnostics()` 提供入队/丢帧/TX 错误/环高水位/字节统计及默认开启的 DWT `task_cycles_last/max`（未实物读取）；`test_telemetry` 覆盖环满、回绕、链式发送与恢复。
- **`Motor` / `Pendulum` 小改动**：`Motor_GetAppliedPWM()` 只读接口；`Pendulum_Snapshot_t` 新增只读的 `angleLoopUpdated`/`positionLoopUpdated`/`safetyStopTriggered`/`safetyStopCount` 遥测诊断字段（不参与控制判断；事件计数使保护停机事件不会因 5ms 采样而漏报，每次事件只报告一帧）。
- **保持原控制**：PID 参数/算法/限幅、安全保护、1ms/5ms/50ms 周期和 OLED 界面**未改**；原 393 项控制/State 回归全部通过。新增遥测使用 `pid_state` 位域（RUN、角度/位置环本拍更新、ADC 有效、自上一遥测帧以来保护停机事件），语义见协议文档。
- 吞吐：应用数据 8,400 B/s，230400 8N1 线路容量 23,040 B/s，占用约 **36.5%**；未使用 DMA（理由与后续选项见 [docs/telemetry.md](docs/telemetry.md)）。

### 2.2 Python 上位机（[host/](host)）

- **PySide6 + PyQtGraph + PySerial**，深色监测台界面（[截图/说明](host/README.md)）：
  - 串口扫描/连接/断开；串口固定 230400 8N1、只读，不发送任何字节；
  - 四维状态数值卡片 + 10 秒滚动波形；实际 PWM 波形；PID/有效性/异常标志与原始位域；
  - 状态图 Y 轴自动量程（θ 连续角可超过 ±2π、α 有效包络 ±150° 不会被裁掉）；当 PID 运行中而 State 数据不完整时，PID 徽标变红并显示警告条提醒先停机（仅界面提示，State 非安全联锁）；
  - 接收频率、成功帧、CRC/格式/错误帧、丢帧/序号缺口、源重启、丢弃字节、记录队列溢出、会话缓冲；
  - “● 开始记录 / ■ 停止记录 / 导出 CSV”：独立记录线程流式写盘、独立导出线程；CSV 保留协议全部字段并明确标记无效数据；
  - 模拟数据模式：200Hz 模拟源经**真实协议编码**后进入与串口相同的字节解析器；可选故障注入（丢帧、CRC 错误、格式错误前缀、摆杆盲区窗口）用于界面和协议调试。
- **线程分离**：串口/模拟接收线程、记录线程、导出线程与 33ms（约 30Hz）UI 刷新 QTimer 解耦；接收 200Hz 不逐帧重绘；记录队列满不阻塞接收。
- **CSV**：28 列固定表头，包含四维状态、实际 PWM、原始 ADC、编码器累计、PID/有效性/状态位与 `reserved`；无效物理量/ADC 写 `nan`，原始整数和布尔标志保留；UTF-8（无 BOM）+ CRLF，`.9g` 保留 float32 精度。详见 [host/README.md](host/README.md) 第 5 节。
- **依赖/启动**：`host/requirements.txt`（另 `requirements-dev.txt`）；`python host/main.py [--sim] [--sim-faults]` 或 `host/run.ps1`/`run.sh`；详见 [host/README.md](host/README.md)。

### 2.3 第二阶段 State（保留）

`State` 在 `Pendulum_Update1ms()` 之后、同一个 TIM1 中断中计算：

```text
theta     横杆角度 [rad]        <- Location，408 counts/rev
theta_dot 横杆角速度 [rad/s]    <- 10ms 窗口 + 20Hz 低通
alpha     摆杆相对竖直向上角度  <- Angle，CENTER_ANGLE=2010，标称 704.6 counts/rad
alpha_dot 摆杆角速度 [rad/s]    <- 1ms 差分 + 20Hz 低通，首次差分初始化
```

- 提供 `State_GetSnapshot()` 线程安全快照、`valid_mask`/`status`、受控 `State_Reset()`、`State_CalibrateThetaZero()`。
- 盲区/异常处理：近竖直武装窗口、ADC 靠轨保护、±150° 工作包络、跳变/编码器尖峰锁存、ADC 缺失 N 拍按 N+1 周期缩放阈值（封顶 10 拍）；锁存不自动解除。
- K4 受控恢复：仅 PID 停止、当前 ADC 有效且摆杆在 `CENTER_ANGLE ±64` 近竖直窗口时，按 K4（或直接调用 `State_Reset()`）才清锁存；不启动电机、不改变 RunState/LED。
- 限制：近竖直窗口/包络/跳变是启发式，盲区上电歧义需按 [docs/state.md](docs/state.md) 规程操作，必要时增加硬件偏置。当前 `valid_mask` 在遥测中如实发送，但不会自动停机。

## 3. 快速开始

### 3.1 打开/修改 CubeMX 配置

- 工具：STM32CubeMX **6.15.0**，STM32Cube FW_F1 **V1.8.7**；直接打开 [daolibai.ioc](daolibai.ioc)。
- 第三阶段只修改了 USART1 波特率（9600 → 230400）；其余 ADC/TIM/GPIO/NVIC 配置未变。**本环境未重跑 CubeMX CLI 生成验证**，只做 `.ioc` 与生成代码的文本一致性核对（见 [docs/build.md](docs/build.md) 第 4 节）。重新生成前请确认 USER CODE/用户源保留，`USART1` 波特率、`main.c` 遥测接入、CMake 用户源、K3/K4 标签及栈/堆配置不被覆盖。

### 3.2 编译

要求 PATH 中有 `arm-none-eabi-gcc`、`cmake`、`ninja`、`arm-none-eabi-objcopy`（STM32CubeCLT 1.18.0 自带）。仓库根目录：

```powershell
$env:Path = "C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.18.0\Ninja\bin;C:\ST\STM32CubeCLT_1.18.0\CMake\bin;" + $env:Path

cmake --preset Release
cmake --build --preset Release --clean-first
```

生成于 `build/Release/`：`daolibai.elf`、`daolibai.hex`、`daolibai.bin`、`daolibai.map`。最终 Release 数值：**Flash 35,476 B / 65,536 B（54.13%），RAM 11,912 B / 20,480 B（58.16%，含 4KB 栈 + 1KB 堆），0 警告/0 错误**；Debug：Flash 49,388 B（75.36%），RAM 11,928 B（58.24%）。镜像与 SHA-256 见 [firmware/README.md](firmware/README.md)；更多构建记录见 [docs/build.md](docs/build.md)。

### 3.3 烧录与上板

1. SWD 接 PA13/PA14、GND、3.3V；电机电源先限流并脱开摆杆/轮子，硬件急停可用。
2. 烧录 `firmware/daolibai.hex`（0x08000000），并核对 [firmware/SHA256SUMS.txt](firmware/SHA256SUMS.txt)。
3. **先调串口**：USB-TTL（3.3V IO）`RXD ← PA9`、`GND ↔ GND`，PA10 不接；上位机选 COM 口连接（230400 8N1）。确认约 200Hz、CRC/格式错误/丢帧为 0、数据合理后，再按 [docs/telemetry.md](docs/telemetry.md) 第 8 节、[docs/hardware-test.md](docs/hardware-test.md) 做 State/K4/PID/保护/长期稳定性验证。
4. 第二阶段与第三阶段均未实物验证；不要跳过 K4 近竖直恢复、盲区锁存、ADC 失效保护停机等检查，也不要把 `valid_mask/status` 当作安全联锁。

### 3.4 上位机快速开始

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r host\requirements.txt
.\.venv\Scripts\python.exe host\main.py --sim     # 无硬件：自动连接内置 200Hz 模拟源
```

正常启动可运行 `python host/main.py` 或 `host/run.ps1`；不接硬件时选择“模拟数据”，勾选“模拟故障注入”可演练 CRC/丢帧/异常锁存与 CSV 的 `nan`。依赖版本、操作、CSV、测试与限制见 [host/README.md](host/README.md)。

## 4. 默认控制基准（保留自原程序，未重新整定）

| 项目 | 默认值 | 配置位置 |
|---|---|---|
| 角度环 Kp / Ki / Kd | 0.28 / 0.01 / 0.36 | `Pendulum_Config.h` |
| 位置环 Kp / Ki / Kd | 0.4 / 0 / 4 | `Pendulum_Config.h` |
| 机械中值 `CENTER_ANGLE` | 2010（第一阶段实物确认） | `Pendulum_Config.h` |
| 中心半宽 `CENTER_RANGE` | 500（安全区间 1511~2509） | `Pendulum_Config.h` |
| PID 输出限幅 | −100 ~ +100 | `Pendulum_Config.h` |
| 角度环 / 位置环周期 | 5ms / 50ms（1ms 控制节拍） | `Pendulum_Config.h` |
| K2/K3 每圈位置步进 / 目标限幅 | ±408 / ±4080 | `Pendulum_Config.h` |
| 遥测帧周期 / 环容量 | 5ms（200Hz）/ 4096 B | `Telemetry_Config.h` |
| 电位器调参 | 默认关闭 | `PENDULUM_RP_TUNE_* = 0` |

> 不要为“让波形更好看”修改 PID 参数、积分/微分公式或机械中值；`CENTER_ANGLE` 必须按实物校准。第三阶段未改控制路径，只增加只读采样/诊断与遥测。

可选：恢复原始电位器调参接口（默认关闭；打开会覆盖已验证 PID 默认值，仅台架限流使用）：

- `PENDULUM_RP_TUNE_ANGLE_LOOP=1`：`Kp=RP1/4095`、`Ki=RP2/4095`、`Kd=RP3/4095`；
- `PENDULUM_RP_TUNE_POSITION_LOOP=1`：`Kp=RP1/4095`、`Ki=RP2/4095`、`Kd=RP3/4095*9`；最多启用一个，验证后恢复 0。

## 5. 目录结构

```text
.
├─ Core/                     CubeMX 生成的 HAL 初始化 + 用户 main/中断文件（USART1 230400）
├─ Drivers/                  STM32F1xx HAL、CMSIS（CubeMX 管理）
├─ other/
│  ├─ AD/                    ADC1_IN8 角度采样（有界 EOC 轮询、超时降级）
│  ├─ Encoder/               TIM3 编码器接口（16 位回绕差值）
│  ├─ Key/                   1ms 节拍、20ms 扫描、松手触发
│  ├─ LED/                   PC13 状态灯（低电平点亮）
│  ├─ Motor/                 TB6612 方向脚 + 安全停机 + 实际施加 PWM 记录
│  ├─ PWM/                   TIM2_CH1 PWM 启动与 0..100 限幅
│  ├─ RP/                    ADC2 电位器（默认不参与调参）
│  ├─ OLED/                  OLED 软件 I2C 驱动、显示 API 与字模（江协原版移植）
│  ├─ Serial/                第一阶段串口调试驱动（保留但不初始化；禁止与遥测阻塞混用）
│  ├─ State/                 第二阶段：四维状态估计、滤波、有效性/盲区锁存、快照
│  ├─ Telemetry/             第三阶段：42B 协议编码/CRC、5ms 采样、环形缓冲、非阻塞 IT 发送、诊断
│  ├─ Timer/                 TIM1 1ms：Pendulum → State → Telemetry
│  ├─ PID/                   原始位置式 PID + 安全 Reset
│  ├─ Pendulum/              串级 PID 业务层、参数集中配置、诊断快照字段
│  └─ Common/                Critical.h 临界区、FaultStop.h 异常停机
├─ host/                     Python 上位机（PySide6/PyQtGraph/PySerial）+ 协议/CSV/模拟/测试 + README
├─ docs/                     协议、遥测设计、硬件、模块、差异、构建、State、测试、风险等 + images/
├─ tests/host/               C 主机回归：控制/State/遥测（944 项）+ README + 桩
├─ firmware/                 第三阶段最终 Release 镜像与 SHA-256
├─ reference/15-倒立摆/      原始标准库工程（未修改）
├─ cmake/, CMakeLists.txt    CMake 构建（用户源文件在 CMakeLists.txt 中）
├─ daolibai.ioc              CubeMX 配置（USART1 230400；其余外设未变）
└─ STM32F103XX_FLASH.ld      链接脚本（64KB Flash / 20KB RAM，栈 4KB/堆 1KB）
```

原始标准库工程的 `Objects/`、`Listings/` 等编译中间产物在本地保留但不纳入 Git；说明见 [reference/README.md](reference/README.md)。`.venv/`、`host/recordings/`、`host/exports/`、`build/`、`host/tests/artifacts/` 等已忽略。

## 6. 文档索引

| 交付内容 | 文档 |
|---|---|
| 通信协议 v1（字段/位域/CRC/对齐/解析统计/测试向量） | [docs/telemetry-protocol.md](docs/telemetry-protocol.md) |
| 第三阶段下位机设计、吞吐/缓冲/诊断、验证记录、上板清单、风险 | [docs/telemetry.md](docs/telemetry.md) |
| 上位机依赖/启动/操作/CSV/线程/模拟/测试/排障 | [host/README.md](host/README.md) |
| 上位机界面截图 | [docs/images/telemetry-host-normal.png](docs/images/telemetry-host-normal.png)、[faults](docs/images/telemetry-host-faults.png) |
| 编译、镜像、C/Python 测试与烧录 | [docs/build.md](docs/build.md) |
| 硬件引脚/外设配置 | [docs/hardware.md](docs/hardware.md) |
| 实物测试步骤（含第三阶段 7B/串口） | [docs/hardware-test.md](docs/hardware-test.md) |
| 模块与数据流说明 | [docs/modules.md](docs/modules.md) |
| 与原标准库工程的差异 | [docs/differences.md](docs/differences.md) |
| 第二阶段 State（公式/有效性/标定/K4 恢复） | [docs/state.md](docs/state.md) |
| 风险与未验证项 | [docs/risks.md](docs/risks.md) |
| 验证记录 | [docs/verification.md](docs/verification.md) |
| C 主机回归测试说明与命令 | [tests/host/README.md](tests/host/README.md) |
| 固件镜像与校验 | [firmware/README.md](firmware/README.md) |
| 原始标准库工程 | [reference/README.md](reference/README.md) |
| GitHub 仓库 | <https://github.com/diankongliu/daolibai> |

## 7. 验证结果摘要

| 验证项 | 结果 |
|---|---|
| Release clean build | 成功；Flash **35,476 B / 65,536 B（54.13%）**，RAM **11,912 B / 20,480 B（58.16%，含 4KB 栈 + 1KB 堆）**；**0 警告/0 错误** |
| Debug clean build | 成功；Flash **49,388 B（75.36%）**，RAM **11,928 B（58.24%）**；**0 警告/0 错误** |
| C 主机回归（TCC 0.9.27 + 桩 HAL/Motor/UART IT） | **944 项，0 失败**：150 控制 + 243 State + 551 遥测；覆盖协议黄金向量、5ms/同拍对齐、实际 PWM、环满/回绕/链式发送/HAL 忙/回调丢失、诊断 |
| Python 单元/线程测试（pytest） | **42 passed**：协议/CRC/流式解析/缺口/回绕/重启、模拟源经真实编解码、CSV/无效 `nan`、假串口只读接收、记录/导出线程 |
| 离屏真实 UI 冒烟 | **PASS**：模拟 200Hz → 数值/波形/状态/统计 → 独立线程记录 CSV → 断开保留 → 故障注入/α 无效显示 → 断开导出/`nan` 校验 → 干净关闭；截图见 docs/images |
| 镜像/符号/静态检查 | Release/Debug 0 警告；`firmware/` 镜像大小/SHA-256 更新；TIM1 ISR 无阻塞串口/OLED；唯一发送为 `Telemetry_Process()` 的 `HAL_UART_Transmit_IT`；`Serial_Init()` 不再调用；`verification.md`/`build.md` 记录 |
| 真实硬件/长期 | **第一阶段**：用户实物确认可稳定倒立（`CENTER_ANGLE=2010`）；**第二阶段 State 与第三阶段遥测：未实物验证**；DWT 耗时、200Hz 连续/长时间、USB-TTL 热插拔、真实上位机联调、CubeMX CLI 再生成均待做 |

## 8. 验证状态与重要风险（详见 [docs/risks.md](docs/risks.md)、[docs/telemetry.md](docs/telemetry.md)、[docs/state.md](docs/state.md)）

1. **State 不是安全联锁**：PID 启停仍使用 Pendulum 自己的 Angle 逻辑；State 的盲区/包络/跳变/尖峰锁存只影响状态有效位，不会自动停机；遥测如实发送 `valid_mask/status`，上位机/分析端必须检查，并保留硬件急停。
2. **第三阶段遥测未实机验证**：230400 8N1 实测时序、HAL IT 链式续发、200Hz 连续无丢帧、DWT 中断耗时、USB-TTL 断开/重连、OLED 主循环停顿下的环余量（485ms）均需按 [docs/telemetry.md](docs/telemetry.md) 第 8 节实测；本 README 不声称已通过。
3. **启动盲区不可辨识**：摆杆下垂停在盲区时 ADC 浮空值可能看似正常；State 的 ±64 码近竖直武装窗口与 ±150° 包络降低误判，但必须按 [docs/state.md](docs/state.md) 规程竖直上电/K4 恢复，必要时硬件偏置。
4. **标定与滤波**：`704.6 counts/rad` 是名义值，须两点法标定；滤波延迟/噪声折中与编码器尖峰锁存代价见 state.md/risks.md。第三阶段遥测不改变这些参数/滤波。
5. **环/发送余量**：4096B 环约 485ms；主循环长时间不启动发送会整帧丢弃（`frames_dropped` 增加、序号缺口），不是控制异常；正常应无丢帧。DWT 每 5ms 的组帧/CRC 开销为静态估算，必须实物读取并确认原倒立/OLED 未受影响。
6. **旧 Serial/printf 不可混用**：本阶段不初始化旧 Serial、不启 RX；旧 `Serial.c` 的阻塞发送/`printf` 若被重新启用会与 HAL UART TX 冲突并破坏实时性。当前无调用路径。
7. **单向无重传**：200Hz 监测采用序号缺口检测，不做应用层重传；CSV 的 `nan` 是无效数据标记，`valid_mask=0` 的通道不得当有效物理量使用；`adc_raw` 在 ADC 本拍失败时保留上一有效码并由 `ADC_SAMPLE_VALID` 判无效。
8. **CubeMX CLI 再生成**：第三阶段未执行；`.ioc`/`usart.c` 文本一致，但未来重新生成仍需按 build.md 第 4 节核对 USER CODE/CMake/波特率/标签/栈堆保留。
9. **第一阶段未专门验证项**：栈/堆高水位、HardFault 安全停机、看门狗（当前无）、主循环 OLED 耗时、RP 调参、旧串口长时间收发；原 PID 无抗积分饱和、长时间大偏差可能积分累积等特性保留。
10. **硬件/机械安全**：TB6612 STBY、限流、电源、机械限位与急停仍由硬件/操作保证；首次上板/故障测试限流并准备切断电源；不要用上位机作安全联锁。

## 9. 原始工程与版权说明

- 原始工程：`C:\Users\lenovo\Desktop\PID入门教程资料\程序源码\程序源码-有注释版\15-倒立摆.rar`，解压后完整保留于 [reference/15-倒立摆](reference/15-倒立摆)；未修改、未用 HAL 代码覆盖。
- 原始 OLED 驱动、字模与各外设模块中的江协科技版权/来源注释均已保留。本移植仅用于学习与控制基准搭建，版权归原作者所有。
- `reference/` 下为原厂代码；正式产品使用请遵循原作者许可与套件资料。
