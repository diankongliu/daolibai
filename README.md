# 江协科技 15-倒立摆 STM32 HAL 库移植工程

将江协科技“15-倒立摆”标准外设库（StdPeriph）工程完整移植到 **STM32F103C8T6 + STM32CubeMX + HAL**，保留原有串级位置式 PID 控制基准，供后续强化学习实验对比使用。

> 本阶段只完成 HAL 移植与传统 PID 控制基准：**没有加入 FreeRTOS、强化学习算法或新的上位机协议**。原始标准库工程完整保留在 [reference/15-倒立摆](reference/15-倒立摆)。

仓库：<https://github.com/diankongliu/daolibai>

## 1. 当前状态

| 项目 | 状态 |
|---|---|
| HAL 工程与 `.ioc` 配置 | 完成，基于原有 CubeMX 空工程扩展，未重建工程 |
| 11 个外设/PID 模块 + `Pendulum` 业务层 | 完成 |
| 原标准库工程保留 | 完成（原文件未修改） |
| Release / Debug 编译 | **通过，0 警告、0 错误** |
| 主机端控制逻辑回归测试 | **150 项检查，0 失败** |
| CubeMX 重新生成兼容性 | 已验证：USER CODE、CMake 用户源、K3/K4 标签、栈/堆配置均保留 |
| 实物/上板测试 | **未执行**（本环境无硬件）；步骤与风险见文档 |
| GitHub 仓库 | 已推送 `main` 分支至 <https://github.com/diankongliu/daolibai> |

**重要：在通电带电机运行前，必须先完成 [实物测试步骤](docs/hardware-test.md) 中的机械中值校准、编码器方向核对和限流台架测试。**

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
  - K1 启动/停止；K2 正转一圈；K3 反转一圈；K4 保留未使用；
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
3. 按 [实物测试步骤](docs/hardware-test.md) 逐项验证，**先校准 `CENTER_ANGLE`，再核对编码器方向与 PWM 方向，最后进行闭环倒立**。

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
│  ├─ Timer/                 TIM1 启动与 HAL 更新回调
│  ├─ PID/                   原始位置式 PID + 安全 Reset
│  ├─ Pendulum/              串级 PID 业务层、参数集中配置
│  └─ Common/                Critical.h 临界区、FaultStop.h 异常停机
├─ reference/15-倒立摆/      原始标准库工程（未修改）
├─ tests/host/               主机端控制逻辑回归测试（150 项）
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

## 7. 验证结果摘要

| 验证项 | 结果 |
|---|---|
| `cmake --preset Release` + clean build | 成功；Flash 32,568 B / 65,536 B（49.69%），RAM 7,488 B / 20,480 B（36.56%，含 4KB 栈 + 1KB 堆）；0 警告/错误 |
| `cmake --preset Debug` + clean build | 成功；Flash 42,912 B（65.48%），RAM 7,488 B（36.56%）；0 警告/错误 |
| 主机回归测试（TCC 0.9.27，桩 HAL） | 150 项检查，0 失败：默认参数、启动门限、5/50ms 时序、串级数值、目标限幅、停机复位、重启无冲击、ADC 失效、int32 位置累计、PID 公式 |
| CubeMX 6.15.0 重新生成 | USER CODE / CMake 用户源 / 标签 / 栈堆配置保留；生成文件与仓库一致 |
| 静态检查 | 无重复 `TIM1_UP_IRQHandler` / `USART1_IRQHandler`；无重复 `MX_*_Init`；HAL 代码无标准外设库调用；TIM1 中断内无 OLED/串口调用 |
| 实物功能/性能 | **未验证** |

## 8. 尚未验证与重要风险（详见 [docs/risks.md](docs/risks.md)）

共同前提：**本环境无开发板、电机与摆杆，无法进行上电/闭环实测。** 以下必须在实物上确认：

1. **机械中值 2010 未必适用于你的套件**：需实测竖直向上的 ADC 值并修改 `CENTER_ANGLE`；偏置会造成稳态误差或持续跑偏。
2. **编码器方向/极性**：保留了原始配置（TI12、CH2 反相、滤波 15），但必须按实物确认位置增加方向与 K2“正转一圈”一致；方向错了闭环会发散。
3. **主循环实时性**：OLED 为软件 I2C 全屏刷新，主循环周期未实测；1ms 控制仍在 TIM1 中断中独立运行，但 K1 响应受主循环拖延，急停主要依靠角度越界/失效保护。
4. **ADC 超时阈值**：ISR 中使用 1000 次有界 EOC 轮询，未在 72MHz 实物上测量最坏耗时；正常转换约 5.67µs。
5. **栈/堆余量**：为 newlib-nano 浮点格式化将栈从 1KB 提升到 4KB、堆从 512B 提升到 1KB；`_dtoa_r` 使用 malloc，实际高水位未在目标板测量。
6. **积分饱和未加抗饱和**：保留原始位置式 PID 算法（仅停机/重启复位）；长时间大偏差下积分可能很大，是原程序的已知特性。
7. **开环传感器断线不会被 ADC 超时识别**：ADC 仍能转换悬空电压；安全保护主要依赖中心区间判断。传感器断线/短路风险需在硬件上评估。
8. **无看门狗**：HardFault/总线错误等异常路径已尽力直接关断电机，但未做故障记录/复位恢复；生产使用建议加独立看门狗与硬件急停。
9. **硬件功率级**：TB6612 的 STBY、电源、电机限流与机械限位不在固件控制内；首次测试必须限流并脱开负载。
10. **OLED/串口/电位器**：OLED 上电延时、新 libc 的 `%f` 显示、RP 调参和串口收发均未硬件验证。

## 9. 原始工程与版权说明

- 原始工程：`C:\Users\lenovo\Desktop\PID入门教程资料\程序源码\程序源码-有注释版\15-倒立摆.rar`，解压后完整保留于 [reference/15-倒立摆](reference/15-倒立摆)；未修改、未用 HAL 代码覆盖。
- 原始 OLED 驱动、字模与各外设模块中的江协科技版权/来源注释均已保留。本移植仅用于学习与控制基准搭建，版权归原作者所有。
- `reference/` 下为原厂代码；正式产品使用请遵循原作者许可与套件资料。
