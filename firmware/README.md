# 固件镜像

本目录是最终 Release 构建产物（`cmake --preset Release`，`-Os -g0`，2026-12-31），包含第一阶段 PID 控制与第二阶段 State 状态采集（默认配置）：

| 文件 | 大小（B） | 说明 |
|---|---:|---|
| [daolibai.hex](daolibai.hex) | 95,278 | Intel HEX；可直接用 STM32CubeProgrammer/ST-Link 烧录，基址 0x08000000 |
| [daolibai.bin](daolibai.bin) | 33,844 | 原始二进制；烧录地址 0x08000000 |
| [daolibai.elf](daolibai.elf) | 288,988 | 带符号的 ELF，可用于 GDB/ST-Link 调试 |
| [SHA256SUMS.txt](SHA256SUMS.txt) | — | 以上三者的 SHA-256 校验值 |

## 校验值

```text
7638F154D898FC6F33D11E9AE929DCE61076CC3D9AE8026E42D776EBA88CBD20  daolibai.bin
395CFA32F0BD7017F2B375B1347D914FC8DFB1279353A5DC2FE09F199A3D9F6D  daolibai.elf
AE4C74B92A0B49AAB537934A3AAF4DFAE30BCD8FAEE1B0F04DF86C750DE9F773  daolibai.hex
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

- 上述镜像是 **传统 PID 基准 + State 状态采集**，未包含 FreeRTOS、上位机协议或强化学习；默认 `CENTER_ANGLE=2010`，已由用户确认第一阶段实物可稳定倒立。第二阶段 State 新增代码尚未实物验证，默认 State 参数（704.6 counts/rad、±64 码武装窗口、±150° 包络等）需按 [docs/state.md](../docs/state.md) 标定/复核。
- 启用 Stage 2 固件后请先按 [docs/state.md](../docs/state.md) 与 [docs/hardware-test.md](../docs/hardware-test.md) 验证 State 与 DWT 耗时，并确认原 PID 倒立仍稳定；首次测试限流并准备切断电源。
- 修改源码后，请重新执行 `cmake --build --preset Release` 并更新本目录镜像与校验值；`firmware/` 不会自动随构建更新。
