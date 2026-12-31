# 倒立摆遥测上位机（第三阶段）

基于 **PySide6 + PyQtGraph + PySerial** 的只读监测与数据记录程序，配合 STM32 下位机
的 200Hz 二进制遥测流。**上位机不向 MCU 发送任何字节**：没有远程启动、电机控制、
PID 调参或固件升级指令；全部功能为接收、显示、校验统计、模拟调试和 CSV 记录/导出。

- 线上协议（权威）：[docs/telemetry-protocol.md](../docs/telemetry-protocol.md)
- 下位机设计/上板清单：[docs/telemetry.md](../docs/telemetry.md)
- 本文：安装与启动、操作说明、CSV 列与无效标记、线程模型、模拟器、测试结果与限制

![正常模拟数据界面](../docs/images/telemetry-host-normal.png)

> 上图：内置模拟源 200Hz 正常数据（离屏截图）。  
> 下图：启用“模拟故障注入”时的盲区锁存帧——α 通道显示“无效”；PID 徽标变红为“PID 运行中 · 状态不完整”，并弹出红色警告条（State 非安全联锁）；CRC/格式/丢帧统计同时可见。

![故障注入模拟界面](../docs/images/telemetry-host-faults.png)

## 1. 功能清单

| 需求 | 实现 |
|---|---|
| 串口扫描、连接、断开 | “刷新串口”调用 `serial.tools.list_ports`；连接后在独立接收线程打开端口，固定 230400 8N1；断开先停记录再退出线程；错误弹窗/状态栏提示 |
| 四维状态实时数值与波形 | 右侧实时状态卡片（有效/无效徽标、数值、单位）；左侧 θ/θ_dot/α/α_dot 四张 10 秒滚动波形；无效通道在波形中留空（NaN）、数值显示“无效” |
| 实际 PWM 波形 | 独立 10 秒滚动图，固定 −105…+105 量程与 0 基准线，显示限幅后真实施加值 |
| PID/有效性/异常显示 | PID 运行、ADC 采样、角度环/位置环本拍更新、四维有效性、保护停机及 `status` 中文锁存/异常标志；同时显示原始十六进制 |
| CRC/错误/丢帧/频率统计 | 链路统计面板：成功帧、CRC 错误、格式错误、错误帧合计、丢帧、序号缺口、源重启、丢弃字节、接收频率、记录队列溢出、会话缓冲 |
| 开始/停止记录、CSV 导出 | “● 开始记录”选 CSV 并流式写盘；“■ 停止记录”排空队列/flush/关闭；“导出 CSV”把当前会话缓冲另存为 CSV；写盘/导出均在独立线程 |
| CSV 保留全部字段与无效标记 | 协议全部字段 + 派生布尔/标志 + 保留字节 + 主机时间；无效物理量写 `nan`，见第 5 节 |
| 接收/记录/UI 分离 | 独立 `AcquisitionThread`、`CsvRecordingWorker`、`CsvExportWorker`；UI 33ms（≈30Hz）定时批量拉取刷新；不逐帧重绘、不在接收线程操作界面 |
| 模拟数据模式 | 模拟器 200Hz 生成逻辑帧 → **真实 `encode_frame` 编码** → 同一 `FrameParser` 解析 → 界面/记录；默认关闭故障注入，可勾选“模拟故障注入”调试异常路径 |
| 无下行控制 | 没有 `ser.write` 调用；不解析/不发送任何控制/调参帧；串口只打开读取 |

## 2. 目录结构

```text
host/
├─ main.py                      程序入口（支持 --sim / --sim-faults / --version）
├─ requirements.txt             运行依赖（PySide6、PyQtGraph、PySerial、NumPy）
├─ requirements-dev.txt         额外测试依赖（pytest；运行程序不需要）
├─ run.ps1 / run.sh             Windows / POSIX 启动脚本（优先使用 .venv）
├─ telemetry_host/
│  ├─ protocol.py               协议 v1 常量、CRC、编码、解码、流式解析、标志辅助（无 Qt）
│  ├─ simulator.py              200Hz 模拟源 + 故障注入 + 节拍器（无 Qt）
│  ├─ recorder.py               CSV 列/行格式、流式写入、导出、RecordingSession（无 Qt）
│  ├─ store.py                  线程安全会话存储与解析统计（无 Qt）
│  ├─ worker.py                 Qt 线程：串口/模拟接收、记录、导出
│  ├─ ui.py                     PySide6 主窗口、PyQtGraph 图、交互与 30Hz 刷新
│  ├─ theme.py                  深色主题样式表/配色
│  └─ __init__.py
├─ tests/
│  ├─ test_protocol.py          协议/CRC/黄金向量/流式解析/错误/缺口/回绕/重启
│  ├─ test_simulator.py         模拟源经真实编码→解析、故障计数、无效 alpha
│  ├─ test_recorder.py          CSV 列、无效 nan、精度、流式/导出、记录队列
│  ├─ test_worker.py            假串口只读接收/打开失败、记录线程排空/错误、导出线程
│  ├─ ui_smoke.py               离屏真实界面冒烟：模拟源→记录→故障→断开导出→截图
│  └─ conftest.py               pytest 路径设置
├─ recordings/                  默认记录目录（.gitignore，不入库）
├─ exports/                     默认导出目录（.gitignore，不入库）
└─ README.md
```

## 3. 环境安装与启动

要求 **Python 3.10+**（本仓库在 Windows 11、**Python 3.14.4** 实测）。实测依赖版本：

| 包 | 实测版本 | requirements 约束 |
|---|---|---|
| PySide6 | 6.12.1 | `>=6.7,<7` |
| pyqtgraph | 0.14.0 | `>=0.13.7,<1` |
| pyserial | 3.5 | `>=3.5,<4` |
| numpy | 2.6.0（由 pyqtgraph 带入） | `>=1.25` |
| pytest（仅测试） | 9.2.0 | `>=8,<10` |

在**仓库根目录**执行：

```powershell
# 1) 创建虚拟环境并安装运行依赖（Windows PowerShell）
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r host\requirements.txt

# 2) 启动
.\.venv\Scripts\python.exe host\main.py
```

也可以使用脚本（同样从仓库根目录或任意目录）：

```powershell
.\host\run.ps1                 # 启动界面
.\host\run.ps1 --sim           # 启动后自动连接 200Hz 模拟源，便于演示
.\host\run.ps1 --sim --sim-faults
```

```bash
# Linux/macOS（如使用 .venv 则自动选用）
sh host/run.sh
sh host/run.sh --sim
```

> 直接使用系统 Python 时，确保已安装 `host/requirements.txt` 中依赖。
> 无桌面环境运行 UI 冒烟测试时需要离屏平台，见第 7 节。

## 4. 操作说明

### 4.1 数据源与连接

1. **模拟模式**：`数据源` 默认第一项为 `模拟数据（内置 200Hz）`；点击“连接”即可，
   无需硬件。`模拟故障注入` 复选框仅在选中模拟数据源且未连接时可用。
2. **串口模式**：把 USB-TTL 插入电脑，点击“刷新串口”，在下拉框选择 `COMx — 描述`，
   点击“连接”。波特率固定为 **230400 8N1**，界面顶部始终显示。
3. 连接中/已连接时数据源、刷新、故障复选框禁用；点击“断开”停止接收。连接失败
   （端口被占用、拔出、驱动错误）会提示并恢复按钮状态。
4. 连接/模拟源启动时，会清零解析统计、会话、图形和待取队列；**断开后当前会话数据
   保留**，可继续“导出 CSV”；下次连接前才清零。
5. 连接后若超过约 2 秒没有新帧，状态点变黄并显示“等待数据”（检查 MCU 是否上电、
   PA9→USB-TTL RXD 接线、GND、波特率和串口占用）；接收频率约 1.2 秒无新帧后显示 0。

### 4.2 实时监视界面

- **波形区**：四张状态图（θ 横杆角度 rad、θ 横杆角速度 rad/s、α 摆杆角度 rad、
  α 摆杆角速度 rad/s）与一张实际 PWM 图（限幅后 −100…+100）。X 轴为相对会话开始的
  时间（秒），滚动窗口约 10 秒。四张状态图的 **Y 轴自动量程**，因此 θ 连续角超过
  ±2π、α 有效角度到达 ±150° 时也能正常显示（不会被初始小量程裁掉）；PWM 图固定
  −105…+105 量程。无效通道的数据点写入 `NaN`，曲线在该处留空。
- **实时状态**：四通道当前值 + 有效/无效徽标。无效时数值显示“无效”（不显示可能
  误导的陈旧数值）；有效时显示 ±4 位小数。
- **PID / 有效性 / 异常**：`PID 运行中/已停止`、`ADC 采样有效/无效`、
  `角度环 本拍更新/未更新`、`位置环 本拍更新/未更新`、`四维状态 有效/不完整`、
  `保护停机 触发/未触发`；下方为中文异常/锁存标志及原始
  `pid_state/valid_mask/status`（`reserved` 非零时也显示）。未知状态/保留位不会丢失，
  原始整数仍在界面与 CSV 中。注意 `保护停机 触发` 对应协议 bit4，是“**自上一遥测帧
  以来发生过保护停机**”的事件位（每次事件只报告一次，非永久锁存）：即使停机发生在
  两个 5ms 帧之间，下一帧仍会显示“触发”；报告后自动清除。它不代表当前仍处于保护
  停机状态或停机发生的精确时刻；当前运行状态看 `PID 已停止/运行中`，持续/锁存的
  故障原因看 `status` 与 `valid_mask`。K1 手动停机不置此位。
- **危险组合告警**：当 `PID 运行中` 而 `State` 数据不完整（任一轮 valid 位缺失，例如
  摆杆 α 无效）时，PID 徽标变红为 `PID 运行中 · 状态不完整`，并显示红色警告条：
  “警告：PID 运行中但 State 数据不完整（非安全联锁）。请先按 K1 停机，扶正摆杆确认
  状态有效后再限流启动。”这只是上位机提示，不会、也不能替代硬件急停或固件安全逻辑。
- **链路统计**：成功帧、CRC 错误、格式错误、错误帧合计、丢帧、序号缺口、源重启、
  丢弃字节、接收频率（约最近 2 秒滑动窗口）、记录队列溢出、会话缓冲（容量与截断/
  UI 待取溢出提示）。
- **数据记录**：“● 开始记录” → 选择/输入 CSV 路径（默认 `host/recordings/telemetry_YYYYMMDD_HHMMSS.csv`）；
  “■ 停止记录” → 不再接收新记录帧，排空记录队列、flush 并关闭文件，界面显示行数/路径；
  “导出 CSV” → 把当前会话快照（最多 60,000 帧）另存到 `host/exports/` 或自选路径。
  三个按钮的可用状态与连接/记录/导出状态联动。

### 4.3 模拟故障注入

勾选“模拟故障注入”后连接模拟源，会按名义帧序号（1,2,3…）周期注入，默认关闭：

| 注入项 | 规则 | 界面/CSV 现象 |
|---|---|---|
| 丢帧 | 每 47 帧丢 1 帧（序号/时间戳仍消耗） | 丢帧、序号缺口 +1；下一成功帧 `seq_lost_before=1` |
| CRC 错误 | 每 31 帧破坏 payload 一位、不更新 CRC | CRC 错误 +1；该帧不入库；下一帧因序号跳过也计丢帧 |
| 格式错误前缀 | 每 59 帧前置伪帧头 `AA 55 02 20` | 格式错误 +1，丢弃字节增加；真帧随后成功解析 |
| 摆杆盲区窗口 | 每 200 帧中的第 150…169 帧（100 ms） | `valid_mask` 清除 alpha/alpha_dot；`status` 置 `ALPHA_BLIND_LATCHED`；α 数值显示“无效”，CSV 写 `nan`，但 ADC 原始码仍有效；窗口后自动恢复（仅模拟源行为，真实固件锁存需受控复位） |

模拟源不会自动注入序号回退/源重启；解析器的重启/回绕行为由单元测试覆盖。
故障演练同时用于验证“无效值不能当有效值显示/记录”的 UI 与 CSV 路径。

## 5. CSV 数据格式

### 5.1 固定列（28 列）

`frame_seq, stm32_timestamp_ms, theta_rad, theta_dot_rad_s, alpha_rad, alpha_dot_rad_s, pwm_applied, adc_raw, encoder_total, pid_state, pid_running, angle_loop_updated, position_loop_updated, adc_sample_valid, safety_stop_triggered, valid_mask, theta_valid, theta_dot_valid, alpha_valid, alpha_dot_valid, all_state_valid, status, status_flags, reserved, seq_lost_before, source_restart, host_time_iso, host_monotonic_ms`

- 协议全部字段均保留：四维物理量、实际 PWM、原始 ADC、编码器累计、`pid_state`、
  `valid_mask`、`status` 及 `reserved`；另派生可读的布尔列和 `status_flags`。
- 编解码/状态位定义见 [docs/telemetry-protocol.md](../docs/telemetry-protocol.md)。
- 文件编码 **UTF-8（无 BOM）**，换行 **CRLF**，`newline=""` 打开，兼容 Excel；
  表头为上述 ASCII 列名。
- 浮点量使用 `format(value, ".9g")`（float32 可无损往返的 9 位有效数字）；
  `host_monotonic_ms` 为相对本会话接收开始的毫秒数（`.3f`）；
  `host_time_iso` 为本地时间 ISO-8601（含时区偏移、毫秒）。
- `reserved` 始终保留原始字节（v1 固件为 0）；`status`/`valid_mask`/`pid_state`
  原始整数列保留未知/保留位，不因未知位拒绝或改写。
- `status_flags` 为已知 `status` 位的英文名按位从低到高用 `|` 连接；无标志为空字符串
  （例如 `ALPHA_BLIND_LATCHED|ADC_SAMPLE_INVALID`）。布尔列写 `0`/`1`。
- `seq_lost_before`：本帧之前因序号缺口推断丢失的帧数（0 表示连续）；
  `source_restart=1` 表示本帧触发了序号重复/回退（源重启）判定，此时不把回退误算为
  海量丢帧，`seq_lost_before=0`。
- `host_monotonic_ms` 与 `host_time_iso` 是**主机接收元数据**，不属于 STM32 线上帧；
  连接/模拟源启动时从 0 重新开始。

### 5.2 无效数据标记

| 场景 | 写入方式 |
|---|---|
| `valid_mask` 某状态位为 0 | 对应 `theta_rad/theta_dot_rad_s/alpha_rad/alpha_dot_rad_s` 写 `nan`（即使帧内仍带陈旧/任意浮点值） |
| `pid_state` 的 `ADC_SAMPLE_VALID` 为 0 | `adc_raw` 写 `nan`（ADC 采样失败时帧内保留的是上一有效原始码） |
| `pwm_applied` | 始终写实际施加的有符号 PWM（0…±100），不因状态无效而隐藏 |
| `encoder_total` | 始终写实际累计计数；theta 因尖峰锁存无效时它仍保留 |
| 所有状态/有效性原始列 | 始终写原始整数；对应布尔列写 0/1 |
| `host_time_iso` 为空 | 仅当直接调用解析器未提供时间时出现（正常接收/模拟不会为空） |

`nan` 是明确的无效标记，不是 0；数据分析时必须结合 `*_valid`、`all_state_valid`、
`status_flags`。`status_flags` 为空**不等于**全部数据有效：例如上电初期
`ALPHA_NOT_ARMED` 会出现在 `status_flags`；而只是某个 `valid` 位缺失（如
`theta_dot` 的 10ms 窗口尚未填满）且 `status=0` 时，`status_flags` 为空但数据仍不完整，
必须看 valid 列。未知/保留位保留在 `status` 原始整数列。

### 5.3 流式记录 vs. 会话导出

- **开始记录 → 停止记录**：接收线程在 `start_recording` 时挂接有界队列
  （8192 帧 ≈ 41 秒）。记录线程独立消费并每 25 行 flush 一次；停止时先摘除队列、
  再排空剩余帧、flush/close。队列满时**不阻塞接收**，丢弃记录帧并在 `frames_dropped`
  与界面“记录队列溢出”中计数（正常情况下不会发生；发生说明磁盘/队列严重慢）。
  流式记录不受 60,000 帧会话上限影响（文件大小仅受磁盘限制）。停止记录时界面
  可能短暂等待（最多约 5 秒）排队写完；这是为保证 CSV 完整关闭。
- **导出 CSV**：对“当前会话缓冲”（`FrameStore`，上限 **60,000 帧 ≈ 5 分钟 @200Hz**）
  做一次快照后由独立线程写盘。超出上限的最旧帧会被截断，界面显示历史截断数；
  记录中的文件不受此上限影响。导出可在连接中或断开后进行；完成后记录面板/状态栏
  显示“上次导出：N 行 → 路径”。导出不影响当前会话或正在进行的记录。
- 若写盘/路径错误（例如目标为目录、无权限）：记录线程置错误并关闭文件；界面弹出
  错误提示并显示已写行数（文件可能不完整）；导出线程则提示导出失败。路径父目录会
  自动创建。

## 6. 线程模型与性能设计

```text
[AcquisitionThread]（串口或模拟源）
   读字节 / 模拟 next_wire() → FrameParser.feed()（200Hz 流）
        ├─ FrameStore.add(frame)        线程安全；UI 30Hz 批量取、导出读快照
        ├─ update parser stats
        └─ 若正在记录：RecordingSession.enqueue(frame) 非阻塞入有界队列
[CsvRecordingWorker]（独立 QThread）
   队列取帧 → CsvStreamWriter → flush/close；停止时先排空
[CsvExportWorker]（独立 QThread）
   会话快照 → CSV 文件
[UI 主线程]
   QTimer 33ms（≈30Hz）→ drain_new() → 批量追加 5 条曲线数据 → 刷新标签/统计
```

- **接收不依赖 UI**：接收线程直接把帧送入会话存储/记录队列；即使 UI 忙于重绘，
  接收和记录仍继续。UI 只以 30Hz 批量拉取（每 tick 约 6-7 帧），不逐帧重绘。
- **记录不阻塞接收**：`queue.put_nowait`；满则计数丢弃。写盘/导出在独立线程；
  不存在 UI 线程直接写 CSV 的路径。
- **串口只读**：`AcquisitionThread` 仅打开、读取、关闭；代码中没有任何 `ser.write`。
  不启用任何下行帧解析。
- **停止顺序**：断开/关闭时先 `set_recording_session(None)`（与接收线程共用锁，
  保证旧会话不再收到帧）→ `stop_event` → 排空队列/关闭文件 → 记录线程退出 →
  再请求采集线程停止并 `wait`。导出线程在关闭时等待完成。关闭窗口时必要时才做
  `terminate()` 兜底，避免 QThread 析构崩溃。
- **30Hz UI 定时器**：`UI_INTERVAL_MS = 33`；波形每通道缓存上限约 2600 点（200Hz 下
  约 13 秒），X 轴滚动显示最近 10 秒，用 NumPy 数组批量 `setData`。接收频率按最近约 2 秒窗口计算，抑制线程调度
  抖动；200Hz 模拟源在实测环境中显示约为 199–202Hz。
- **内存**：会话缓冲 60,000 帧（约 5 分钟）；UI 待取队列 12,000 帧（约 60 秒）；
  记录队列 8,192 帧；波形 5×2600 点。所有均有界。

## 7. 测试与验证

### 7.1 运行测试（仓库根目录）

```powershell
# 单元/线程测试（不访问真实串口；测试用 .venv 已装 requirements-dev.txt）
.\.venv\Scripts\python.exe -m pytest host\tests\test_protocol.py host\tests\test_simulator.py host\tests\test_recorder.py host\tests\test_worker.py -q

# 离屏真实 UI 冒烟（模拟源→界面→记录→故障→断开导出→截图）
.\.venv\Scripts\python.exe host\tests\ui_smoke.py

# 或运行全部 pytest（ui_smoke.py 不是 test_*.py，不会被自动收集）
.\.venv\Scripts\python.exe -m pytest host\tests -q
```

自 2026-12-31 在 Windows 11 / Python 3.14.4 的实测结果：

| 测试 | 结果 |
|---|---|
| pytest：`test_protocol.py` + `test_simulator.py` + `test_recorder.py` + `test_worker.py` | **42 passed**，退出码 0 |
| `host/tests/ui_smoke.py`（`QT_QPA_PLATFORM=offscreen`） | **UI SMOKE PASS**，退出码 0 |
| C 主机回归（`test_pendulum` 150 + `test_state` 243 + `test_telemetry` 551） | **944 项，0 失败**（见 [tests/host/README.md](../tests/host/README.md)） |
| 真实 STM32 / USB-TTL 串口 | **未验证**（本环境无开发板；需按第 8 节与 `docs/telemetry.md` 上板） |
| 长时间（≥30 分钟）/高负载记录 | **未验证** |

UI 冒烟脚本最近一次实际运行摘要：正常模拟源接收 540+ 帧、接收频率 ≈200Hz；
流式记录约 150 行并校验 CSV 表头/连续性；故障模拟得到 CRC/格式/丢帧统计，捕获
α 无效帧并截图；断开后导出当前会话约 160 行，校验无效 α 行为 `nan` 且带
`ALPHA_BLIND_LATCHED`；最后干净关闭窗口。具体行数随调度略有浮动，脚本断言
下限与不变量而非固定数字。

脚本生成（已 gitignore，不入库）：

```text
build/host_artifacts/ui_sim_normal.png
build/host_artifacts/ui_sim_faults.png
build/host_artifacts/ui_recording.csv
build/host_artifacts/ui_export_faults.csv
```

`docs/images/` 中的两张 README 截图即由该脚本生成后复制。

### 7.2 测试覆盖

- **协议**：CRC 已知向量（`"123456789" → 0x29B1`、文档黄金帧 `0x4D8E`）、黄金帧
  逐字节、负/零/极值浮点与 32 位边界、随机 100 帧 round-trip、reserved/未知位保留、
  非法长度/魔数/版本/CRC、逐字节分片与跨分片 magic、粘包/噪声、CRC 单比特错误
  后重同步（含 payload 内伪 magic）、格式错误伪头、截断残帧+真帧、序号缺口/连续缺口/
  回绕/重复/回退重启、统计快照、标志辅助。
- **模拟器**：真实编码→解析 100 帧全线字段与范围、θ/α 与编码器/ADC 一致性、
  故障注入精确计数（200 帧：190 成功、CRC 6、格式 3、丢帧 10、缺口 9）、盲区窗口
  valid/status 与后续恢复、`process` 解析。故障节奏常量为断言的一部分，防止无意
  更改。
- **CSV**：28 列固定表头、协议全部字段、部分/全部无效时逐通道 `nan`、ADC 无效
  `nan`、原始 `status_flags` 与保留字节、`.9g` float32 可逆、UTF-8 无 BOM + CRLF、
  流式/空导出/嵌套目录、写后关闭、目标为目录的错误、记录队列满计数、故障流端到端。
- **Qt 线程**：用假串口验证 serial 模式打开配置（230400 8N1）、分片读取→解析→
  存储→停止/关闭、**确认零次 write**、打开失败错误信号；仅 CRC 坏帧/纯噪声、尚无
  成功帧时解析统计仍即时刷新；记录线程 50 帧排空写盘、每 25 行刷新统计、错误路径
  （目标为目录）设置错误并完成；导出线程异步写快照。
- **UI 冒烟**（离屏，真实 MainWindow / QThreads / QTimer / PyQtGraph）：
  窗口/控件与 30Hz 定时器；模拟源连接与实时数值/波形/曲线数据；链路统计/频率；
  开始记录（独立记录线程）→停止→CSV 校验；断开保留会话；故障源连接、α 无效时
  界面显示“无效/不完整”、红色 PID 告警与独立警告条、状态标志与统计更新；断开后
  导出、`nan` 行校验；**状态图 Y 轴自动量程回归**（注入 θ=6.67 rad、α=−1.0 rad 的
  合成帧并断言 viewRange 覆盖该值）；干净关闭。

### 7.3 测试边界

- 上述 UI 冒烟在 **Qt offscreen** 平台运行（Windows 未安装 `PySide6/lib/fonts` 时需
  `QT_QPA_FONTDIR=C:\Windows\Fonts`，脚本自动设置；否则文字会显示为方框）。真实
  Windows 桌面启动使用系统字体，已在本环境生成截图确认布局/中文渲染（1480×940）。
- **没有真实 USB-TTL/STM32 的串口联调**。`test_worker.py` 用假 `serial.Serial`
  验证了读取/解析/停止/错误代码路径与无写操作，但不能替代电气/驱动/波特率实测。
- UI 冒烟记录 ~0.8–1.3 秒，不覆盖长时间记录、磁盘写满、系统休眠、USB 热插拔/重连
  或高 CPU 负载；这些列为上板/台架验收项。
- 截图字体在不同平台可能由系统字体回退；布局为 1480×940，最小窗口 1180×720。

## 8. 串口硬件接线与上板步骤

1. **USB-TTL（3.3V IO 电平）**：模块 `RXD` ← STM32 **PA9**；`GND` ↔ STM32 `GND`。
   **不要**把模块 `TXD` 接到 PA10（本阶段不使用 RX，上位机也不发送）。若 USB-TTL
   与 MCU 分别供电，必须共地；不要接 5V 电平到 PA9。模块 TX 可悬空。
2. 烧录第三阶段 `firmware/daolibai.hex`（本仓库最终 Release 镜像；真实下位机当前
   固件在 `build/Release`，交付镜像见 [firmware/README.md](../firmware/README.md)）。
3. 打开上位机，刷新串口，选择对应 COM 口（230400 固定），连接；应看到：
   - 接收频率约 200Hz、成功帧持续增加；
   - 无异常时 CRC/格式/丢帧/重启/丢弃字节均为 0（或偶发线路噪声应能定位）；
   - θ/α 数值、单位、有效性、PWM 与 `docs/telemetry.md` 上板清单一致。
4. 先不接电机/脱开摆杆调试串口与记录；正式倒立/故障注入测试按
   [docs/hardware-test.md](../docs/hardware-test.md) 与 [docs/telemetry.md](../docs/telemetry.md)
   第 8 节限流、急停要求执行。
5. 记录数分钟后停止，用 Excel/Python 检查行数≈200×秒数、STM32 时间戳递增、
   `nan` 仅出现在对应 valid=0 的通道、异常列与界面一致；也测试一次“导出 CSV”。
6. 拔插 USB-TTL/重新连接：上位机新连接会清零统计与会话；先断开再关串口工具，
   避免端口被其它程序占用。

## 9. 已知限制与排障

| 现象/限制 | 说明与处理 |
|---|---|
| 连接失败 `PermissionError`/`Access denied` | 端口被串口助手/其它程序占用；关闭后重试。上位机不提供强制独占参数 |
| 已连接但“等待数据” | 核对 MCU 上电与固件、PA9→USB-TTL RXD、GND、230400 8N1、TX 是否有输出；本阶段 RX 不接线、主机不发任何字节 |
| CRC 错误/格式错误持续增加 | 先核对共地/杜邦线/电平与波特率，再确认是否烧录第三阶段固件；模拟故障注入关闭后再正常连接 |
| 丢帧/序号缺口 | 线路上丢帧会同时表现为序号缺口和下一帧 `seq_lost_before`；固件环满也表现为连续缺口。先看下位机 `frames_dropped`/`ring_high_watermark`（见 `docs/telemetry.md`）与是否有 USB-TTL 接收端阻塞 |
| 频率显示偏 200 或瞬时抖动 | 接收线程按真实到达时间计算，约 2 秒窗口；Windows 桌面调度会有 ±数 Hz 抖动；持续偏低检查丢帧/串口 |
| 记录队列溢出 | 磁盘慢/写盘被阻塞；界面“记录队列溢出”>0 说明有记录帧未写入 CSV，但串口接收未阻塞。停止记录后文件为已写部分，建议清理磁盘/避免网络盘 |
| 导出少于已接收帧数 | 会话缓冲上限 60,000 帧（约 5 分钟），超限只保留最近部分；导出前界面显示历史截断数。长时间完整记录请用“开始记录”流式写盘 |
| CSV 中 `nan` | 有效位为 0 的通道/ADC；不要按 0 处理；用 `theta_valid` 等、`valid_mask`、`all_state_valid` 判断 |
| `status_flags` 为空但数据不完整 | 有效性由 `valid_mask`/`*_valid` 决定；例如上电初 `ALPHA_NOT_ARMED` 在武装后消失，仍应看 valid 列 |
| “保护停机 触发”后下一帧变回“未触发” | bit4 是事件报告位而非锁存：每次保护停机只报告一帧；帧因环满被丢弃时顺延到下一成功帧，同一帧间隔内多次保护停机只报一次。当前是否仍停机看 `PID 运行状态`，原因看 `status`；K1 手动停机不置位 |
| 界面卡顿 | 波形每 30Hz 更新、每图约 2600 点；如机器负载高可降低窗口/刷新（改 `ui.py` 常量）；记录/导出在线程中 |
| 离屏截图中文为方框 | 设置 `QT_QPA_FONTDIR=C:\Windows\Fonts`（脚本已处理）；正常桌面不受影响 |
| 无下行控制/调参 | 按设计，本阶段仅监测；如需控制需另立安全评审与协议版本 |
| 真实串口/长时间未验证 | 必须按 `docs/telemetry.md` 第 8 节上板；本 README 不声称已通过实物验证 |

## 10. 快速 API/字段对照

| 层次 | 关键对象/函数 |
|---|---|
| 协议 | `protocol.encode_frame(frame) -> bytes`、`decode_frame(wire) -> TelemetryFrame`、`FrameParser.feed(data, host_mono_ms=..., host_time_iso=...)`、`ParserStats`、`crc16_ccitt_false` |
| 模拟 | `Simulator(inject_faults=False).next_wire()`、`Pacer`、`FAULT_*` 常量 |
| 记录 | `CSV_COLUMNS`、`frame_to_csv_row`、`CsvStreamWriter`、`export_frames_csv`、`RecordingSession` |
| 存储 | `FrameStore.add/drain_new/session_frames/get_parser_stats/snapshot_info` |
| 线程 | `AcquisitionThread`、`CsvRecordingWorker`、`CsvExportWorker` |
| UI | `MainWindow.connect_source/disconnect_source/start_recording/stop_recording/export_session`；`latest_frame`、`parser_stats`、`is_connected`、`is_recording` |
| 启动 | `host/main.py [--sim] [--sim-faults]` |
