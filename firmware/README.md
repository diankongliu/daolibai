# 固件镜像

本目录是第三阶段最终 Release 构建产物（`cmake --preset Release --clean-first`，`-Os -g0`，2026-12-31），包含第一阶段 PID 控制、第二阶段 State 状态采集和第三阶段 200Hz USART1 遥测发送（默认配置）：

| 文件 | 大小（B） | 说明 |
|---|---:|---|
| [daolibai.hex](daolibai.hex) | 99,860 | Intel HEX；可直接用 STM32CubeProgrammer/ST-Link 烧录，基址 0x08000000 |
| [daolibai.bin](daolibai.bin) | 35,476 | 原始二进制；烧录地址 0x08000000 |
| [daolibai.elf](daolibai.elf) | 290,432 | 带符号的 ELF，可用于 GDB/ST-Link 调试 |
| [SHA256SUMS.txt](SHA256SUMS.txt) | — | 以上三者的 SHA-256 校验值 |

> 与第二阶段镜像（bin 33,924 B / hex 95,503 B / elf 289,068 B）不同；烧录前请核对大小/校验值，避免误烧不含遥测的旧固件。

## 校验值

```text
E23BE2DEC125ED8EB2ABC2F7257A71F8BF5A7C6FA455D5EB1010C883DE432008  daolibai.bin
0502B91F36F62249112543F717711212D542508B6450A6E64970A24C01BFD2F4  daolibai.elf
36E8C7CD14C912D7EC6B9F55CA95EA593CE1445F17CA3762F782142519BC3841  daolibai.hex
```

在 PowerShell 中核对：

```powershell
Get-FileHash firmware\daolibai.hex -Algorithm SHA256
Get-Content firmware\SHA256SUMS.txt
```

## 烧录

```powershell
STM32_Programmer_CLI.exe -c port=SWD -w firmware\daolibai.hex -v -rst
```

或使用 STM32CubeProgrammer GUI，选择 `daolibai.hex`，起始地址 `0x08000000`。

## 注意

- 上述镜像是 **传统 PID 基准 + State 状态采集 + USART1 230400 8N1 单向遥测**，未包含 FreeRTOS、强化学习或任何下行控制/调参协议；默认 `CENTER_ANGLE=2010`，第一阶段已由用户确认实物可稳定倒立。
- **第二阶段 State 与第三阶段遥测新增代码尚未实物验证**：默认 State 参数（704.6 counts/rad、±64 码武装窗口、±150° 包络等）需按 [docs/state.md](../docs/state.md) 标定/复核；遥测串口、200Hz/DWT 耗时与长时间稳定性需按 [docs/telemetry.md](../docs/telemetry.md) 第 8 节验证。
- 第三阶段 USART1 为 **230400 8N1 仅发送**：PA9→USB-TTL RXD、GND，PA10 不接；无 RX 中断、无远程命令。旧 `Serial` 模块保留但不再初始化，其阻塞发送不得与遥测混用。
- 首次上板请先不接电机或脱开摆杆调通串口，再按 [docs/hardware-test.md](../docs/hardware-test.md) 限流并准备切断电源。启用遥测后先确认原 PID 倒立仍稳定。
- 本镜像的 Release/Debug 编译与主机测试结果见 [docs/build.md](../docs/build.md)、[docs/telemetry.md](../docs/telemetry.md)；镜像大小/哈希核对是烧录前的重要步骤。
- 修改源码后，请重新执行 `cmake --build --preset Release` 并更新本目录镜像与校验值；`firmware/` 不会自动随构建更新。
