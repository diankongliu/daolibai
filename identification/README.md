# 第四阶段：旋转式倒立摆第一版线性状态空间系统辨识

本目录是独立于固件、PID 和现有上位机的离线辨识工程。它读取现有 CSV 遥测数据，
在固定状态定义下用普通最小二乘拟合离散线性状态空间模型，完成单步/多步离线验证，
并生成中文报告与图。**本阶段不修改 STM32 固件、PID 参数/控制逻辑或现有上位机，
不提高到强化学习训练或实物控制。**

> **当前状态：初步候选模型，尚未通过独立实物实验验证。** 结果只能用于技术审核和
> 下一轮数据采集方案评估，不能作为闭环稳定性证明，也不能直接用于 RL 训练或实物控制。
> 详细结果、限定条件与结论见 [results/identification/report.md](../results/identification/report.md)。

## 1. 本次数据与结果摘要

- 输入：`data/raw/PID_balance_01.csv`（由用户提供的 `PID_balance_01.csv` 原样复制，
  SHA-256 均为 `8A5DA556951E01B979906C95B347E2E6B45F4372EF450B5AB8D73445393DE567`；程序只读它）。
  原始 **6123** 行、可用 **6123** 行、剔除 **0** 行；STM32 时间戳全部为严格 5 ms 间隔，
  `angle_loop_updated=1` 在 6123/6123 帧出现，记录时长 30.610 s。
- 顺序划分（单个文件内 70% / 15% / 15%）：拟合集 4286 行（4285 个单步转移）、
  验证集 918 行（917 个转移）、留出测试集 919 行（918 个转移）。
- 模型：`s[k+1] = Ad s[k] + Bd u[k] + c`，状态顺序
  `[theta, theta_dot, alpha, alpha_dot]`，`u = pwm_applied/100.0`，采样周期 0.005 s。
  仅用拟合集转移拟合，标准化统计量也只来自拟合集；最终矩阵还原为原始物理单位，
  未施加强制稳定化。
- 留出测试集单步 RMSE（完整模型，θ / dθ/dt / α / dα/dt）：
  `0.007934 / 0.357013 / 0.012296 / 1.264461`；完整模型在四个状态上均为最低单步 RMSE。
  但相对无 PWM 线性模型，单步 RMSE 仅改善 **0.35% / 0.25% / 1.98% / 1.30%**，
  不能判定为明显改善。
- 多步（记录 PWM、窗口内不重注入真实状态）在 0.1 s / 0.5 s / 1 s 时，部分状态
  误差显著增长（例如 θ：`0.0933 → 1.2868 → 3.8330` rad，dθ/dt 也明显增长）；
  在测试集的 3 个步长 × 4 个状态的 12 个组合中，完整模型仅 6 个组合 RMSE 最低。
  这是离线开环滚动预测，**不是真实闭环稳定性验证**。
- `Ad` 特征值模约为 `[0.999913, 0.987988, 0.987988, 0.338990]`，谱半径约
  `0.999913`；没有为“稳定”而修改矩阵。倒立摆开环本身可能不稳定，不能只凭特征值
  是否大于 1 判定辨识失败或系统稳定。

所有数值以本次生成的 [report.md](../results/identification/report.md)、
[metrics.json](../results/identification/metrics.json)、
[model.json](../results/identification/model.json) 为准。

## 2. 目录结构

```text
identification/
├─ __init__.py
├─ __main__.py              # python -m identification 入口
├─ cli.py                   # 命令行参数、运行摘要
├─ constants.py             # 状态顺序、字段、划分比例、模型标签
├─ data_quality.py          # CSV 读取、过滤、连续段、主机/STM32 时间诊断
├─ dataset.py               # 每文件顺序 70/15/15、转移与滚动窗口、无泄漏不变量
├─ modeling.py              # numpy.linalg.lstsq 拟合、标准化还原、单步/滚动递推
├─ evaluation.py            # RMSE/MAE/R²、多步端点指标、分布统计、模型比较
├─ plotting.py              # Agg 后端生成三张图
├─ reporting.py             # 中文 Markdown 报告
├─ pipeline.py              # 端到端流程与 JSON 输出
├─ requirements.txt
├─ README.md
└─ tests/
   ├─ helpers.py            # 合成数据/CSV 辅助，只写临时文件
   ├─ test_modeling.py
   ├─ test_data_quality.py
   ├─ test_dataset.py
   ├─ test_evaluation.py
   ├─ test_real_data.py
   └─ test_multi_file_pipeline.py

data/raw/PID_balance_01.csv          # 只读输入副本（原样）
results/identification/
├─ model.json
├─ metrics.json
├─ data_quality.json
├─ report.md
├─ single_step_prediction_test.png
├─ multi_step_rollout_test.png
└─ multi_step_rmse_test.png
```

## 3. Windows 安装与运行（优先使用工程现有 `.venv`）

在仓库根目录（`D:\cubemx daima\daolibai`）打开 PowerShell。工程已有
Python 3.10+ 的 `.venv` 时直接使用它；本工程实测环境为 Python 3.14.4、
NumPy 2.6.0、Matplotlib 3.11.2、pytest 9.2.0。

```powershell
cd "D:\cubemx daima\daolibai"
$env:PYTHONUTF8 = "1"

# 仅首次/依赖变化时安装；只装到当前工程虚拟环境
.\.venv\Scripts\python.exe -m pip install -r identification\requirements.txt

# 运行辨识，生成 results\identification 全部产物
.\.venv\Scripts\python.exe -m identification `
  --input data\raw\PID_balance_01.csv `
  --output-dir results\identification

# 运行自动化测试
.\.venv\Scripts\python.exe -m pytest identification\tests -q
```

如果 `.venv` 尚不存在：

```powershell
cd "D:\cubemx daima\daolibai"
# 将 3.11 换成机器上可用的 Python 3.10+ 版本（本工程在 3.14.4 实测）
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r identification\requirements.txt
```

说明：

- 必须从仓库根目录运行（`python -m identification` 需要能导入 `identification` 包）。
- CLI 默认参数已经是 `--input data\raw\PID_balance_01.csv --output-dir results\identification`，
  因此也可以简化为 `.\.venv\Scripts\python.exe -m identification`。
- 当前工程 `host` 上位机有 PySide6 等额外依赖；本阶段不启动/不依赖上位机，
  `requirements.txt` 只列出离线辨识和测试所需包，不会改动已有上位机代码。
- 如果控制台中文显示异常，先执行 `$env:PYTHONUTF8 = "1"`；JSON/报告文件本身始终为 UTF-8。
- 运行会覆盖 `results/identification` 下同名生成文件，但不会写 `data/raw`、固件或上位机目录。

### 多份独立实验文件

`--input` 支持多个 CSV。程序对**每个文件内部**按可用行的原始时间顺序独立做
70%/15%/15% 划分，然后按子集汇总；不会把一个文件的转移接到另一个文件，也不会跨
数据集边界。下面的 `experiment_02.csv` 是**占位文件名**，请先替换为实际存在的
独立实验文件；仓库当前只提供 `PID_balance_01.csv`。

```powershell
# 示例（仅作命令格式说明；experiment_02.csv 需替换为真实文件）
.\.venv\Scripts\python.exe -m identification `
  --input data\raw\PID_balance_01.csv data\raw\experiment_02.csv `
  --output-dir results\identification
```

## 4. 数据处理口径

### 4.1 字段、状态、输入与采样周期

- 使用字段：`frame_seq`、`stm32_timestamp_ms`、`theta_rad`、`theta_dot_rad_s`、
  `alpha_rad`、`alpha_dot_rad_s`、`pwm_applied`、`valid_mask`、`pid_running`、
  `status`、`safety_stop_triggered`、`seq_lost_before`、`source_restart`。
  `all_state_valid`、`angle_loop_updated`、`position_loop_updated` 仅作只读审计/交叉检查。
- 状态顺序固定：`s = [theta, theta_dot, alpha, alpha_dot]`，单位 `rad / rad/s / rad / rad/s`。
- 控制输入：`u = pwm_applied / 100.0`，为归一化满量程 PWM 指令（±1 对应 ±100），
  **不是实测电压/电流/转矩**。
- 采样周期固定 `0.005 s`，只使用 `stm32_timestamp_ms` 验证/构造；绝不使用主机接收时间。
  `pwm_applied`/状态同帧采样；`u[k]` 对应 `s[k+1]`。

### 4.2 行过滤与连续段

逐行检查以下条件；任一不满足则整行剔除，且**不会补 0 或插值**：

1. 必需字段齐全、可解析、状态值有限；PWM 在 `[-100, 100]`。
2. `valid_mask == 0x0F`（四维全有效）；若 `all_state_valid` 存在则必须为 1。
3. `status == 0`（无锁存/异常/未武装/ADC 无效标志）。
4. `pid_running == 1`。
5. `safety_stop_triggered == 0`。

即使逐行有效，以下情况也会切断连续段，不跨段构建转移/滚动窗口：
`frame_seq` 不连续或 `seq_lost_before > 0`、`source_restart == 1`、
STM32 时间戳非递增或相邻间隔不等于 5 ms、两个可用行之间存在被过滤行。
保护停机/非运行帧被剔除后的空档同样切断连续段。**口径说明**：序号断裂、重启或
时间戳异常的行若数值本身有效，会保留为新连续段的起点；只有前述无效/缺失/非运行/
保护停机行才整行剔除。无论哪种情况，都不构建跨越异常边界的转移或滚动窗口。
逐项检查汇总、过滤原因计数、连续段数和断点原因写入 `data_quality.json`，并在报告中列出。

### 4.3 固件时序与输入对齐

核对（只读）依据：

- `other/Timer/Timer.c:34-43`：TIM1 1 ms 回调依次调用
  `Pendulum_Update1ms()` → `State_Update1ms()` → `Telemetry_Task1ms()`。
- `other/Pendulum/Pendulum.c:191-241`：先采样 ADC/编码器，再每 5 ms 计算角度内环
  PID 并 `Motor_SetPWM()`；位置外环每 50 ms 在其后更新。
- `other/State/State.c:248-255`：State 在控制之后只读取控制前完成的采样快照，
  不重新触发 ADC/编码器。
- `other/Telemetry/Telemetry.c:190-245`：遥测同一临界区读取状态快照和
  `Motor_GetAppliedPWM()`；`angle_loop_updated=1` 表示本拍刚写入新 PWM。
- `other/Motor/Motor.c:61-108`：PWM 先写方向脚/CCR，再记录实际施加指令。

因此同一帧 `s[k]` 的传感器基础来自控制更新前，`u[k]` 是控制更新后实际施加的指令；
`u[k]` 在接下来 5 ms 作用于系统，下一帧为 `s[k+1]`。本数据 6123/6123 帧都有
`angle_loop_updated=1`，支持该对齐。**但该对齐尚未经独立实物同步测量/实验验证**；
`theta_dot`/`alpha_dot` 含滤波历史，K1 相位、帧间隐藏事件、电机功率级延迟以及
实际转矩映射均未验证。因此 `model.json` 将状态标为
`supported_by_firmware_order_and_frame_flags_not_independently_verified`，而不是已完全验证。

### 4.4 划分与防泄漏

- 每个文件内按**可用行原始时间顺序**划分 70%/15%/15%，不随机打乱、不按目标排序；
  整数百分比向下取整，余数归入留出测试集。
- 先划分子集；转移只从同一文件、同一子集、同一连续段的相邻行构建，因此
  跨数据集边界、跨文件、跨断点的转移被完全排除。
- 多步窗口只从同一文件/子集/连续段内取连续 `H+1` 行，跨边界/文件/断点同样排除。
- 拟合与标准化只用拟合集；验证/测试集只用于评估。`tests/test_dataset.py` 用
  “前 70% 完全一致、后 30% 大幅改动”的两份合成数据验证模型参数和标准化统计量不随
  验证/测试集变化；`tests/test_real_data.py` 对本数据检查转移/窗口计数。

## 5. 模型辨识与验证方法

- 模型：`s[k+1] = Ad s[k] + Bd u[k] + c`，`Ad 4×4`、`Bd 4×1`、`c 4×1`。
- 仅使用 `numpy.linalg.lstsq` 普通最小二乘，无正则化、无稳定性投影。
- 特征标准化只使用拟合集的均值/总体标准差（ddof=0），截距与目标不标准化；
  最终参数已按公式还原到原始物理单位。`model.json` 同时报告标准化后设计矩阵与
  原始物理单位设计矩阵的秩、奇异值、条件数、样本数、残差平方和。
- 基准：
  1. 持久性模型：`s_hat[k+1] = s[k]`；
  2. 无 PWM 线性模型：`s_hat[k+1] = A_no_pwm s[k] + c_no_pwm`，仅拟合集拟合；
  3. 完整状态空间模型（含 PWM）。
- 单步：用真实 `s[k]` 和记录 `u[k]` 预测 `s[k+1]`；逐子集、逐状态计算
  RMSE、MAE、R²（`1 - SSE/SST`，SST 围绕该子集真实目标均值；零方差目标为 null）。
- 多步：0.1 s / 0.5 s / 1 s = 20 / 100 / 200 步。每个窗口只在起点注入一次真实状态，
  窗口内部使用记录 PWM 递推，**不重新注入真实状态**；所有 horizon 共用按最大步长
  构建的同一批窗口并取端点。还输出逐状态、逐模型 RMSE 随步长曲线。
- **离线滚动预测不是真实闭环稳定性验证**：输入来自历史 PID 闭环记录，不是独立激励；
  预测没有真实传感器反馈、执行器、限幅、故障保护或噪声。不能据此判断闭环稳定或
  反事实控制器性能。

### 输入对齐/单位说明

`Ad` 的行/列顺序与状态顺序一致；`Bd` 的第 i 行表示 `u` 每增加 1 个归一化满量程单位
对状态 i 的增量贡献；`c` 为原始状态单位。`Bd` 的经验物理含义受未标定的
PWM→电压/转矩映射、机械死区/摩擦、滤波延迟影响，不应直接当作物理模型参数。

## 6. 输出文件

| 文件 | 内容 |
|---|---|
| `model.json` | `Ad`、`Bd`、`c`、状态顺序/单位、输入定义、采样周期、输入对齐证据与限制、拟合诊断、特征值、基线参数、模型局限 |
| `metrics.json` | 各子集单步指标（三模型×四状态 RMSE/MAE/R²）、多步端点指标、窗口计数、模型对比、输入/状态分布与直方图、划分清单 |
| `data_quality.json` | 逐文件原始/可用/剔除计数、过滤原因、连续段/断点、序号/STM32 时间戳/主机时间诊断、对齐标志证据；文件 SHA-256 |
| `report.md` | 中文辨识报告（含矩阵、全指标表、图、特征值分析、PWM 增益结论、不足和数据补充建议） |
| `single_step_prediction_test.png` | 留出测试集真实状态与三种模型单步预测对比 |
| `multi_step_rollout_test.png` | 测试集固定第一个 1 s 窗口的真实轨迹与完整模型 0.1/0.5/1 s 滚动预测，附同窗口记录 PWM |
| `multi_step_rmse_test.png` | 测试集所有窗口的 RMSE 随步长曲线（三模型×四状态，对数纵轴） |

JSON 使用 `allow_nan=False`，无 `NaN/Infinity` 非法 JSON；报告与图由同一套指标生成。

## 7. 自动化测试

```powershell
.\.venv\Scripts\python.exe -m pytest identification\tests -q
```

当前测试共 **28 项**（均不修改真实 CSV、固件、PID 或上位机）：

| 文件 | 覆盖内容 |
|---|---|
| `test_modeling.py` | 已知参数合成状态序列的 `lstsq` 参数恢复；拟合集标准化与物理单位还原；无 PWM 模型；输出维度；抖动用模型自身递推、不重注入真实后续状态；持久性模型；特征值分析不修改矩阵；秩亏设计矩阵如实报告 |
| `test_data_quality.py` | 缺失/非有限/无效状态/`status`/非运行/保护停机/PWM 越界/重启标志/非法字段过滤及原因计数；序号丢失、设备重启、过滤空档切断段；时间戳间隔异常、重复/回退切断段；主机时间异常仅诊断不参与过滤；缺列/空文件报错 |
| `test_dataset.py` | 70/15/15 整数划分与边界、顺序不洗牌；单文件转移不跨子集；滚动窗口连续且使用记录输入；不跨过滤行；多文件按实验独立划分且不跨文件；验证/测试集剧烈变化不影响拟合参数与标准化统计量（防泄漏） |
| `test_evaluation.py` | RMSE/MAE/R²（含零方差 R²=null）；多步共用窗口与端点指标；形状校验；逐 step RMSE；PWM/持久性增益比较；输入直方图与阈值计数 |
| `test_real_data.py` | 真实 CSV SHA-256 与 6123 行质量断言；完整流水线端到端生成所有 JSON/PNG/报告并校验维度、计数与关键结论文本 |
| `test_multi_file_pipeline.py` | 两个 CSV 文件的多文件端到端流程（含过滤行；测试用同一原始数据的两个文件副本，不代表独立实验）；校验按文件独立划分/汇总、报告与模型局限中的文件数/行数/输入统计动态生成，且不把单文件数据事实写进多文件报告 |

测试中的合成数据全部由临时文件构造；真实数据仅以只读方式加载，并核对
SHA-256 未被改动。

## 8. 关键限制与下一步

1. **单一短记录、闭环 PID 数据**：仅 30.61 s 单次运行，记录从运行中段开始；
   `u` 与状态强相关，不是独立激励，无法可靠推断反事实控制器或开环动力学。
2. **旋转非线性**：θ 原始范围约 −0.80..13.89 rad（>2 圈）；以原始连续 θ 为线性
   特征的 LTI 模型只是局部/近似，跨圈和大幅值泛化存疑。
3. **输入激励有限**：拟合集 u 标准差约 0.091，|PWM|≥20 仅 140/4286 帧，无饱和帧。
4. **四维状态不保证马尔可夫**：两个角速度含滑窗/低通历史；滤波延迟会进入残差。
5. **PWM 增量贡献很小且多步不稳健**：单步测试 RMSE 最大改善仅 1.98%；部分状态长步长误差增长，
   完整模型并非处处优于基准。**尚不能判定加入 PWM 带来明显改善。**
6. **尚未独立实物验证**：对齐、传感器标定、PWM→转矩映射、功率级延迟、K1/K2/K3 等
   隐藏事件均需受控实验确认。
7. **需要补充数据**：建议在保持 PID 不变的前提下采集 3–5 次独立实验，包含更丰富的
   安全激励幅度/带宽、更多工况（更大 θ/α、不同位置目标）、更长时间、操作与故障标记，
   并优先采用整文件留出测试；同时做示波器/逻辑分析仪同步对齐验证与物理量标定。

**本阶段到此进入技术审核，不推进强化学习仿真或控制。** 具体建议见报告第 9–11 节。
