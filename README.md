# 江协科技 15-倒立摆 STM32 HAL 库移植工程

将江协科技“15-倒立摆”标准外设库（StdPeriph）工程完整移植到 **STM32F103C8T6 + STM32CubeMX + HAL**，保留原有串级位置式 PID 控制基准，并在此基础上新增强化学习所需的四维状态采集模块 `State`。

> 当前没有加入 FreeRTOS、强化学习训练/推理或新的上位机协议。原始标准库工程完整保留在 [reference/15-倒立摆](reference/15-倒立摆)。
>
> **进度说明**：第一阶段 HAL/PID 已由用户在实物确认可稳定倒立（`CENTER_ANGLE=2010`）；第二阶段 `State` 已完成编译与主机测试，但**尚未在实物上验证**，启动/盲区注意事项见 [docs/state.md](docs/state.md)。

仓库：<https://github.com/diankongliu/daolibai>

## 1. 当前状态

| 项目 | 状态 |
|---|---|
| HAL 工程与 `.ioc` 配置 | 完成，基于原有 CubeMX 空工程扩展，未重建工程 |
| 11 个外设/PID 模块 + `Pendulum` 业务层 | 完成（第一阶段） |
| **第二阶段：State 四维状态模块** | 完成代码、编译与主机回归；**未实物验证** |
| 原标准库工程保留 | 完成（原文件未修改） |
| Release / Debug 编译 | **通过，0 警告、0 错误** |
| 主机端回归测试（控制 + State） | **393 项检查，0 失败**（150 控制 + 243 State） |
| CubeMX 重新生成兼容性 | 已验证：USER CODE（含 `State.h`/`State_Init`）、CMake 用户源（含 State）、K3/K4 标签、栈/堆配置均保留 |
| 实物/上板测试 | **第一阶段：用户实物验证可稳定倒立（中值 2010）**；第二阶段 `State`：**未实物验证**；其它故障注入/性能项见风险文档 |
| GitHub 仓库 | `main` 分支已推送至 <https://github.com/diankongliu/daolibai>（含第一阶段和第二阶段提交） |

**重要：** 新增的 `State` 是数据质量估计，**不是电机安全联锁**，也没有改变已验证的 PID 启停逻辑；其有效位、盲区/异常锁存和上电操作规程必须结合 [docs/state.md](docs/state.md) 使用。第一阶段机械中值已确认 2010；如需复现/维护或测试故障路径，仍见 [实物测试步骤](docs/hardware-test.md)。

## 2. 实现要点

- 保持原结构与周期：
  - `TIM1` 1ms 更新中断；
  - 每 1ms 采集角度 `ADC1_IN8`、编码器增量 `TIM3`，并累计位置；
  - 角度环每 **5ms** 更新一次，位置环每 **50ms** 更新一次；
  - 外环输出 `LocationPID.Out` 修正内环目标 `AnglePID.Target = CENTER_ANGLE - LocationPID.Out`；
  - 内环输出经限幅后直接控制 `TIM2_CH1` PWM。
- 保留原始默认参数：
  - 角度环 `Kp=0.28, Ki=0.01, Kd=0.36`；
  - 位置环 `Kp=0.4, Ki=0, Kd=4`；
  - `CENTER_ANGLE=2010`、`CENTER_RANGE=500`，输出限幅 ±100；
  - K2/K3 位置目标步进 ±408，限幅 ±4080；
  - 参数集中在 [Pendulum_Config.h](other/Pendulum/Pendulum_Config.h)。
- 保留功能：
  - K1 启动/停止；K2 正转一圈；K3 反转一圈；K4 在 PID 停止且摆杆近竖直时受控恢复 State 锁存（不启动电机）；
  - OLED 显示两环参数、目标值、实际值、输出值；
  - LED 指示运行状态；
  - 摆杆超出中心区间自动停机；
  - 电位器调参接口保留，**默认关闭**（编译期宏，见下）。
- 必要安全增强（详见 [差异说明](docs/differences.md) 的“安全相关改动”）：
  - 上电默认停止，PWM=0，PWM/CCR 双重限幅；
  - ADC 采样失败/超时、角度越界在 1ms 中断内立即停机；
  - 启动要求采样有效且角度严格位于安全区间；停止/重启复位 PID 历史、积分与输出，避免重启微分冲击；
  - 编码器增量采用无符号差值回绕处理；位置累计使用 `int32_t`；
  - 共享变量使用 `volatile` + 短临界区，OLED 只读取一致快照；
  - 硬件异常（HardFault 等）和初始化错误路径直接撤掉电机驱动；
  - 栈 4KB、堆 1KB（支持 newlib-nano 浮点 `printf`）。

### 第二阶段新增：四维状态采集（State）

新增 [other/State/](other/State) 模块，在 `Pendulum_Update1ms()` 之后、同一个 TIM1 中断中计算：

```text
theta     横杆角度 [rad]        <- Location，408 counts/rev
theta_dot 横杆角速度 [rad/s]    <- Speed，10ms 窗口 + 20Hz 低通
alpha     摆杆相对竖直向上角度  <- Angle，CENTER_ANGLE=2010，标称 704.6 counts/rad
alpha_dot 摆杆角速度 [rad/s]    <- 1ms 差分 + 20Hz 低通，首次差分初始化
```

- 参数集中在 [State_Config.h](other/State/State_Config.h)；复用已有 `Angle/Speed/Location`，State 本身不重读 ADC/编码器。
- 提供 `State_GetSnapshot()` 短临界区线程安全快照、`valid_mask`/`status` 有效性/故障位、受控 `State_Reset()`、`State_CalibrateThetaZero()`。
- 盲区/异常处理：近竖直武装窗口、ADC 靠轨保护、±150° 工作包络、跳变/编码器尖峰锁存、ADC 缺失 N 拍按 N+1 周期缩放阈值（封顶 10 拍）；锁存不自动解除。
- **K4 受控恢复**：仅在 PID 停止、当前 ADC 有效且摆杆位于 `CENTER_ANGLE ±64` 码近竖直窗口时，按下并松开 K4 才清除 State 锁存；不满足时拒绝，不清锁存；不会启动电机/点亮 LED/改变 RunState。直接调用 `State_Reset()` 也执行同一组校验。
- **重要限制**：摆杆处于下方盲区时 ADC 可能浮空到看似正常的中值，上电时无法仅凭单次 ADC 判断；必须按 [docs/state.md](docs/state.md) 的启动/Reset 规程操作，必要时增加硬件偏置。`State` 有效位不控制电机，PID 仍使用原安全逻辑。
- 详情/公式/标定方法/修改清单：[docs/state.md](docs/state.md)。

## 3. 快速开始

### 3.1 打开/修改 CubeMX 配置

- 工具：STM32CubeMX **6.15.0**，STM32Cube FW_F1 **V1.8.7**。
- 打开 [daolibai.ioc](daolibai.ioc) 即可。该工程沿用用户原有空工程的 RCC/SYS 和目录结构，新增 ADC1/ADC2/TIM1/TIM2/TIM3/USART1 与 GPIO 配置。
- 重新点击 GENERATE CODE 不会覆盖用户代码：`main.c`、`stm32f1xx_it.c` 的 USER CODE 区域、`CMakeLists.txt` 中的用户源文件、`.ioc` 标签与栈/堆配置均已验证保留。
- 注意：CubeMX 日志可能出现与本 MCU 无关的 `VP_RIF_VS_RIF1 cannot be retrieved` 提示（原空工程也复现），不影响生成结果；生成的 `tim.c/adc.c/usart.c/gpio.c/main.h` 已验证正确。

### 3.2 编译

要求 PATH 中有 `arm-none-eabi-gcc`、`cmake`、`ninja`、`arm-none-eabi-objcopy`（STM32CubeCLT 1.18.0 自带）。在仓库根目录执行：

```powershell
# Windows + STM32CubeCLT 1.18.0 示例
$env:Path = "C:\ST\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.18.0\Ninja\bin;C:\ST\STM32CubeCLT_1.18.0\CMake\bin;" + $env:Path

cmake --preset Release
cmake --build --preset Release
```

生成文件位于 `build/Release/`：

- `daolibai.elf`（调试）
- `daolibai.hex`
- `daolibai.bin`
- `daolibai.map`

仓库 [firmware/](firmware) 已存放本次最终 Release 镜像及 SHA-256，可直接用 STM32CubeProgrammer / ST-Link 烧录 `.hex`（起始地址 `0x08000000`）。详细构建记录与内存占用见 [编译与烧录](docs/build.md)。

### 3.3 烧录与测试

1. SWD 接 PA13/PA14、GND、3.3V；电机电源建议先限流并脱开摆杆/轮子。
2. 烧录 `firmware/daolibai.hex`。
3. 第一阶段已由用户实物验证可稳定倒立（`CENTER_ANGLE=2010`）。烧录包含 State 的第二阶段固件后，先按 [docs/state.md](docs/state.md) 第 4/7 节验证状态数值、近竖直武装、盲区锁存、Reset 与 DWT 耗时，再确认原 PID 倒立仍稳定；完整复现/故障测试清单见 [实物测试步骤](docs/hardware-test.md)。

## 4. 默认控制基准（来自原始程序，未重新整定）

| 项目 | 默认值 | 配置位置 |
|---|---|---|
| 角度环 Kp / Ki / Kd | 0.28 / 0.01 / 0.36 | `Pendulum_Config.h` |
| 位置环 Kp / Ki / Kd | 0.4 / 0 / 4 | `Pendulum_Config.h` |
| 机械中值 `CENTER_ANGLE` | 2010 | `Pendulum_Config.h` |
| 中心半宽 `CENTER_RANGE` | 500（安全区间 1511~2509） | `Pendulum_Config.h` |
| PID 输出限幅 | -100 ~ +100 | `Pendulum_Config.h` |
| 角度环 / 位置环周期 | 5ms / 50ms | `Pendulum_Config.h` |
| K2/K3 每圈位置步进 | ±408 | `Pendulum_Config.h` |
| 位置目标限幅 | ±4080（10 圈） | `Pendulum_Config.h` |
| 电位器调参 | 默认关闭 | `PENDULUM_RP_TUNE_* = 0` |

> 不要为了“看起来更平滑”修改 PID 参数、积分/微分公式或机械中值；`CENTER_ANGLE` 必须按实物校准。原始 `PID_Update` 的积分与微分计算方式未被修改。

### 可选：恢复原始电位器调参接口

原始程序中的旋钮调参代码是被注释掉的。本工程保留 `RP_GetValue(1..4)` 与 `RP_Init()`，并在 [Pendulum_Config.h](other/Pendulum/Pendulum_Config.h) 中提供默认关闭的编译期开关：

- `PENDULUM_RP_TUNE_ANGLE_LOOP=1`：`Kp=RP1/4095`、`Ki=RP2/4095`、`Kd=RP3/4095`；
- 或 `PENDULUM_RP_TUNE_POSITION_LOOP=1`：`Kp=RP1/4095`、`Ki=RP2/4095`、`Kd=RP3/4095*9`。

两者最多启用一个。打开后会覆盖默认 PID 参数，仅建议在限流台架上验证旋钮/ADC2 硬件时使用；恢复默认基准请改回 0 并重新编译。

## 5. 目录结构

```text
.
├─ Core/                     CubeMX 生成的 HAL 初始化 + 用户 main/中断文件
├─ Drivers/                  STM32F1xx HAL、CMSIS（CubeMX 管理）
├─ other/
│  ├─ AD/                    ADC1_IN8 角度采样（有界 EOC 轮询、超时降级）
│  ├─ Encoder/               TIM3 编码器接口（16 位回绕差值）
│  ├─ Key/                   1ms 节拍、20ms 扫描、松手触发
│  ├─ LED/                   PC13 状态灯（低电平点亮）
│  ├─ Motor/                 TB6612 方向脚 + 安全停机
│  ├─ PWM/                   TIM2_CH1 PWM 启动与 0..100 限幅
│  ├─ RP/                    ADC2 电位器（默认不参与调参）
│  ├─ OLED/                  OLED 软件 I2C 驱动、显示 API 与字模（江协原版移植）
│  ├─ Serial/                USART1 9600 驱动、接收中断/回调、printf 重定向
│  ├─ State/                 第二阶段：四维状态估计、滤波、有效性/盲区锁存、快照
│  ├─ Timer/                 TIM1 启动与 HAL 更新回调
│  ├─ PID/                   原始位置式 PID + 安全 Reset
│  ├─ Pendulum/              串级 PID 业务层、参数集中配置
│  └─ Common/                Critical.h 临界区、FaultStop.h 异常停机
├─ reference/15-倒立摆/      原始标准库工程（未修改）
├─ tests/host/               主机端控制与 State 回归测试（150 + 243 = 393 项）
├─ docs/                     配置、模块、差异、构建、测试、风险文档
├─ firmware/                 Release 固件镜像与 SHA-256
├─ cmake/, CMakeLists.txt    CMake 构建（用户源文件在 CMakeLists.txt 中）
├─ daolibai.ioc              CubeMX 配置（可直接打开/重新生成）
└─ STM32F103XX_FLASH.ld      链接脚本（64KB Flash / 20KB RAM，栈 4KB/堆 1KB）
```

原始标准库工程的 `Objects/`、`Listings/` 等编译中间产物在本地保留但不纳入 Git；源代码、Keil 工程文件与库文件保留。说明见 [reference/README.md](reference/README.md)。

## 6. 模块与文档索引

| 交付内容 | 文档 |
|---|---|
| 1. 完整 HAL 工程 | 本仓库；构建说明见 [docs/build.md](docs/build.md) |
| 2. 外设配置与引脚分配 | [docs/hardware.md](docs/hardware.md) |
| 3. 代码模块与功能说明 | [docs/modules.md](docs/modules.md) |
| 4. 与原标准库工程差异 | [docs/differences.md](docs/differences.md) |
| 5. 编译结果、验证记录 | [docs/build.md](docs/build.md)、[docs/verification.md](docs/verification.md) |
| 6. 实物测试步骤 | [docs/hardware-test.md](docs/hardware-test.md) |
| 7. 尚未验证的问题与风险 | [docs/risks.md](docs/risks.md) |
| 8. GitHub 提交 | <https://github.com/diankongliu/daolibai> |
| 主机端回归测试 | [tests/host/README.md](tests/host/README.md) |
| 固件镜像与校验 | [firmware/README.md](firmware/README.md) |
| **第二阶段：State 状态模块（公式/有效性/标定/修改清单）** | [docs/state.md](docs/state.md) |

## 7. 验证结果摘要

| 验证项 | 结果 |
|---|---|
| `cmake --preset Release` + clean build | 成功；Flash **33,924 B / 65,536 B（51.76%）**，RAM **7,584 B / 20,480 B（37.03%，含 4KB 栈 + 1KB 堆）**；0 警告/错误 |
| `cmake --preset Debug` + clean build | 成功；Flash **46,804 B（71.42%）**，RAM **7,592 B（37.07%）**；0 警告/错误 |
| 主机回归测试（TCC 0.9.27，桩 HAL） | **393 项检查，0 失败**：150 项原控制逻辑 + 243 项 State（换算、窗口/低通、首次差分、ADC 失效、N+1 间隙边界、武装、盲区/包络/跳变/尖峰锁存、K4 受控恢复门限、theta 零点、快照位） |
| CubeMX 6.15.0 重新生成 | USER CODE / CMake 用户源 / 标签 / 栈堆配置保留；生成文件与仓库一致 |
| 静态检查 | 无重复 `TIM1_UP_IRQHandler` / `USART1_IRQHandler`；无重复 `MX_*_Init`；HAL 代码无标准外设库调用；TIM1 中断内无 OLED/串口调用 |
| 实物功能/性能 | 第一阶段：用户实物验证可稳定倒立（`CENTER_ANGLE=2010`）；**第二阶段 State 未实物验证**；DWT 耗时/长期/故障注入仍待测 |

## 8. 验证状态与重要风险（详见 [docs/risks.md](docs/risks.md)、[docs/state.md](docs/state.md)）

**第一阶段**（HAL/PID/OLED/按键/驱动）已由用户确认可稳定倒立，机械中值 2010；本环境没有开发板，**第二阶段 State 新增代码尚未实物验证**。以下必须在上板采集前确认：

1. **State 不是安全联锁**：现有 PID 启停仍使用 Pendulum 自己的 Angle 逻辑；State 的盲区/包络/跳变/尖峰锁存只影响状态有效位，不会自动停电机。上层采集程序必须检查 `valid_mask/status`，并保留硬件急停。
2. **启动盲区不可辨识**：摆杆下垂停在盲区时，ADC 抽头开路可浮空到看似正常的中值。State 增加了 ±64 码近竖直武装窗口与 ±150° 工作包络来降低误判，但若浮空值恰落在武装窗口内仍可能误武装；必须竖直上电/Reset，必要时在 PB0 增加硬件偏置电阻。
3. **包络/靠轨/跳变是启发式**：不能保证捕获所有传感器容差/机械差异导致的缓慢盲区漂移；默认 150° 包络还会牺牲更靠近盲区的大角度数据。调整 `STATE_ALPHA_VALID_ENVELOPE_RAD`、`RAIL_GUARD` 后必须重新验证。
4. **摆杆比例/方向需标定**：`704.6 counts/rad` 是按 333° 有效行程的初始标称值；必须用 [docs/state.md](docs/state.md) 的两点法标定，并确认顺时针/逆时针符号与后续网络约定一致。
5. **编码器尖峰代价**：`|Speed|>12 counts/ms` 会让 theta/theta_dot 锁存无效；`Location` 已被原驱动累加，State 无法恢复真实位置；Reset 后可能需要重新标定 theta 零点或重启。
6. **滤波延迟与耗时**：10ms 窗口 + 20Hz LPF 为噪声/延迟折中，尚未针对训练效果评估；State 1ms 耗时估计约 20–40µs，**必须用 DWT 实测并确认启用 profile 后 5/50ms 控制仍稳定**。
7. **盲区外仍可能漏检/误判**：传感器断线、ADC 异常漂移等场景不能仅靠 State 有效位保护；原 ADC 超时/故障路径和第一阶段故障注入尚未专门实测。
8. **第一阶段未专门验证项**：栈/堆高水位、HardFault 安全停机、看门狗（当前无）、主循环 OLED 刷新耗时、RP 调参、串口长时间收发。
9. **原 PID 已知特性保留**：无抗积分饱和；长时间大偏差可能积分累积；运行中 K2/K3 目标阶跃仍有 Kd 微分冲击。本阶段未修改已验证控制参数/算法。
10. **硬件/机械安全**：TB6612 STBY、限流、电源、机械限位与急停仍由硬件/操作保证；Stage 2 首次测试请限流并准备好切断电源。

## 9. 原始工程与版权说明

- 原始工程：`C:\Users\lenovo\Desktop\PID入门教程资料\程序源码\程序源码-有注释版\15-倒立摆.rar`，解压后完整保留于 [reference/15-倒立摆](reference/15-倒立摆)；未修改、未用 HAL 代码覆盖。
- 原始 OLED 驱动、字模与各外设模块中的江协科技版权/来源注释均已保留。本移植仅用于学习与控制基准搭建，版权归原作者所有。
- `reference/` 下为原厂代码；正式产品使用请遵循原作者许可与套件资料。
