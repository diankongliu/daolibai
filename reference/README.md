# 原始标准库工程参考

本目录保留了用户提供的原始工程，供逐模块对照与回归比较；**未对原文件作任何修改，也没有把 HAL 代码覆盖到原工程上**。

- 来源压缩包：`C:\Users\lenovo\Desktop\PID入门教程资料\程序源码\程序源码-有注释版\15-倒立摆.rar`
- 解压后位置：`reference/15-倒立摆/`
- 原始工程：江协科技“15-倒立摆”，STM32F103C8T6 + 标准外设库（StdPeriph），Keil MDK 工程。
- 目录：`Hardware/` 外设驱动、`User/` main/PID/中断、`System/` Timer/Delay、`Start/` 启动与 CMSIS、`Library/` STM32F10x 标准外设库、Keil 工程文件。

## Git 与构建产物

本地完整解压内容（包括 `Objects/`、`Listings/`、`Project.uvguix.*`）保留在工作区。为保持仓库精简且不提交用户/机器相关的编译产物，`.gitignore` 排除了：

- `reference/15-倒立摆/Objects/`
- `reference/15-倒立摆/Listings/`
- `reference/15-倒立摆/Project.uvguix.*`

源代码、字库、启动文件、标准外设库、Keil 工程/配置仍在 Git 中。排除项在本地仍存在，不影响原始工程完整归档；如需要原始编译产物，可从来源 RAR 重新解压。

## 使用说明

- `reference/` **不参与 HAL 工程构建**，也不被 `CMakeLists.txt` 引用。
- 该工程的原版 Keil 工程名与路径保留；直接打开前请备份，避免 Keil 改写原文件。
- 原工程与 OLED/字模中江协科技版权注释保留；版权归原作者所有，详见各源文件头部。

## 主要对照点

| 原始模块 | HAL 移植位置 |
|---|---|
| `User/main.c` 中的串级 PID、按键、OLED、TIM1 中断 | `other/Pendulum/` + `Core/Src/main.c` + `other/Timer/` |
| `User/PID.c/.h` | `other/PID/`（`PID_Update` 未改） |
| `Hardware/Motor.c/.h`、`PWM.c/.h` | `other/Motor/`、`other/PWM/` |
| `Hardware/Encoder.c/.h` | `other/Encoder/` |
| `Hardware/AD.c/.h`、`RP.c/.h` | `other/AD/`、`other/RP/` |
| `Hardware/Key.c/.h`、`LED.c/.h` | `other/Key/`、`other/LED/` |
| `Hardware/OLED.c/.h`、`OLED_Data.c/.h` | `other/OLED/` |
| `Hardware/Serial.c/.h` | `other/Serial/` |
| `System/Timer.c/.h` | `other/Timer/` |

完整差异说明见 [docs/differences.md](../docs/differences.md)。
