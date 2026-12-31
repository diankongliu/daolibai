# 固件镜像

本目录是最终 Release 构建产物（`cmake --preset Release`，`-Os -g0`，2026-12-31）：

| 文件 | 大小（B） | 说明 |
|---|---:|---|
| [daolibai.hex](daolibai.hex) | 91,686 | Intel HEX；可直接用 STM32CubeProgrammer/ST-Link 烧录，基址 0x08000000 |
| [daolibai.bin](daolibai.bin) | 32,568 | 原始二进制；烧录地址 0x08000000 |
| [daolibai.elf](daolibai.elf) | 283,248 | 带符号的 ELF，可用于 GDB/ST-Link 调试 |
| [SHA256SUMS.txt](SHA256SUMS.txt) | — | 以上三者的 SHA-256 校验值 |

## 校验值

```text
F47B8177A55D7A9E2727F43A54E41472591417C009312D639D4DCA0050CFAD1A  daolibai.bin
ADD628F05DBA1DA96A02098D20EC63EBA54C77C08615D59F33816178DF9C52AE  daolibai.elf
AB853213AE7A82D3DCEDB3424D5EE387E32D99BA703182B29CECD4488D62CA6A  daolibai.hex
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

- 上述镜像是 **传统 PID 基准**，未包含 FreeRTOS 或强化学习；默认 `CENTER_ANGLE=2010`，**必须按你的实物校准后重新编译**（见 [docs/hardware-test.md](../docs/hardware-test.md)）。
- 本镜像未在真实硬件上烧录/测试；烧录前请阅读 [docs/risks.md](../docs/risks.md)，首次测试请限流并脱开摆杆。
- 修改源码后，请重新执行 `cmake --build --preset Release` 并更新本目录镜像与校验值；`firmware/` 不会自动随构建更新。
