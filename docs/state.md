# 第二阶段：四维状态采集模块（State）

本阶段在已通过实物验证的 PID HAL 工程上，新增 `other/State/`，把现有 `Angle`、`Speed`、`Location` 统一转换为强化学习所需的四维物理状态。**没有改变电机控制方式、PID 参数/周期、OLED 界面或任何驱动**，也没有新增上位机协议或强化学习训练代码。

> **State 的有效位不是电机安全联锁。** 现有 `Pendulum_ToggleRun()` 仍只依据它自己的 `Angle` 有效位和 1510~2510 窗口启停；State 在盲区/异常时只会把状态标记为无效并锁存，不会自动切断 PID 或电机。若后续需要把状态故障接入启停，应作为控制层的单独变更进行评审和实物验证。

## 1. 状态定义与数据来源

| 状态 | 单位 | 定义 | 数据来源（均来自现有 Pendulum，不重复读外设） |
|---|---|---|---|
| `theta` | rad | 横杆角度（默认连续角，零点可标定） | `Pendulum.Location`（TIM3 编码器累计计数） |
| `theta_dot` | rad/s | 横杆角速度 | `Pendulum.Speed`（1ms 编码器增量），10ms 滑动窗口 + 低通 |
| `alpha` | rad | 摆杆相对竖直向上的角度 | `Pendulum.Angle`（ADC1 原始 12 位值）与 `CENTER_ANGLE` |
| `alpha_dot` | rad/s | 摆杆角速度 | 相邻 `alpha` 的固定 1ms 差分 + 低通 |

State 每拍只是复制一次 `Pendulum_GetSnapshot()` 与 `Speed`（同一短临界区），**不调用 `AD_GetValueChecked`，不调用 `Encoder_Get`**；主机测试对此有断言。

## 2. 计算公式

### 2.1 横杆角度

```text
counts = Location - theta_zero_counts              (theta_zero_counts 默认 0，可用 API 标定)
theta  = theta_direction * counts * (2*pi / 408)   (STATE_THETA_WRAP_ENABLE=0，默认连续角)
```

开启 `STATE_THETA_WRAP_ENABLE=1` 时，先用整数取模把 `counts` 折到 `[-204, 203]`（408 计数/圈），再乘比例；范围为 `[-pi, pi)`。默认不折叠，保持连续角度，便于直接由 `theta` 求导/观测；如果神经网络希望周期状态，可开启 wrap 或自行使用 `sin/cos`。wrap 开启时 `theta` 在边界跳变而 `theta_dot` 连续，这是角度折叠的正常现象。

- `Location` 是 1ms 更新、`int32_t` 累计；State 只读它，不写它。
- 默认零点为上电位置（`Location=0`）。`State_CalibrateThetaZero()` 可在参考姿态把当前 `Location` 设为内部零点；不改变 `Location` 或 K2/K3 目标。
- 参数 `STATE_ENCODER_COUNTS_PER_REV=408` 按江协套件配置；改编码器/传动比时改这里。

### 2.2 横杆角速度（考虑 408 计数/圈量化）

1ms 差分的量化台阶为 `2*pi/408/0.001 ≈ 15.4 rad/s` 每计数。直接 1ms 差分噪声过大，因此：

```text
窗口 W = 10 个 1ms Speed 增量
S[k]  = sum_{i=0..W-1} Speed[k-i]                       (counts / W ms)
raw_theta_dot[k] = theta_direction * S[k] * (2*pi/408) / (W * 0.001)
theta_dot[k] = theta_dot[k-1] + a_th * (raw_theta_dot[k] - theta_dot[k-1])
a_th = 1 - exp(-2*pi * 20Hz * 0.001s) ≈ 0.1175
```

- W=10 时量化台阶降至约 **1.54 rad/s**，再由 20Hz 低通进一步平滑；代价是窗口 5ms 群延迟 + LPF 约 8ms。
- 窗口未填满前 `theta_dot` 无效；第一个有效窗口直接用原始值初始化滤波器（不从 0 爬升），之后一阶低通。
- 参数集中在 [State_Config.h](../other/State/State_Config.h)；截止频率为 0 视为关闭该低通。

### 2.3 摆杆角度与角速度

```text
alpha = alpha_direction * (Angle - CENTER_ANGLE) / 704.6
raw_alpha_dot = (alpha[k] - alpha[k-1]) / 0.001
alpha_dot[k] = alpha_dot[k-1] + a_al * (raw_alpha_dot - alpha_dot[k-1])
a_al = 1 - exp(-2*pi * 20Hz * 0.001s) ≈ 0.1175
```

- `CENTER_ANGLE` 直接复用 `Pendulum_Config.h` 的 **2010**（机械中值只有一个来源，标定中心时控制与状态同步更新）。
- `704.6 counts/rad` 是初始标称比例：按 360° 旋转电位器（SV01A103AEA01R00）约 333° 有效行程、0~4095 码推导：`4095 / (333° × π/180) ≈ 704.6`。不同器件/安装需用第 4 节方法标定。
- 默认 `STATE_ALPHA_DIRECTION=+1`：顺时针倾斜时 ADC 增大（江协硬件测试说明）；`STATE_THETA_DIRECTION=+1`：顺时针横杆旋转编码器增大。两轴采用一致的顺时针正方向，可按机械/接线用宏单独翻转。
- 摆杆实际可测名义范围约 `-2.85 .. +2.96 rad`（中心 2010 非电气中点 2048 导致不对称）；向下约 `±π` 是约 27° 的盲区，**不可测**。
- 首次有效样本 `alpha` 有效、`alpha_dot` 无效；第二个有效样本用首个差分直接初始化 LPF；ADC 短暂失效后同理重新建基准。

### 2.4 默认参数总表

| 宏 | 默认 | 含义 |
|---|---|---|
| `STATE_SAMPLE_PERIOD_MS` | 1 | 采样/差分周期；必须等于 `PENDULUM_CONTROL_PERIOD_MS`（编译期检查） |
| `STATE_ENCODER_COUNTS_PER_REV` | 408 | 横杆编码器每圈计数 |
| `STATE_THETA_DIRECTION` | +1 | 横杆正方向（编码器计数符号） |
| `STATE_THETA_ZERO_COUNTS` | 0 | 横杆零点（编码器累计计数） |
| `STATE_THETA_WRAP_ENABLE` | 0 | 0=连续角，1=折叠 [-π,π) |
| `STATE_ALPHA_ADC_COUNTS_PER_RAD` | 704.6 | 摆角传感器 ADC 码/弧度（需按实物标定） |
| `STATE_ALPHA_DIRECTION` | +1 | 摆杆正方向（ADC 符号） |
| `STATE_ALPHA_ADC_RAIL_GUARD` | 8 码 | ADC 靠轨保护；`raw<=8` 或 `raw>=4087` 判盲区 |
| `STATE_ALPHA_MAX_RATE_RAD_S` | 100 rad/s | 单拍跳变阈值 = 100 × 0.001 = 0.1 rad/拍（≈70.46 码） |
| `STATE_ALPHA_VALID_ENVELOPE_RAD` | 2.618 rad (150°) | 工作包络；|alpha| 超限即锁存（0 关闭） |
| `STATE_ALPHA_ARM_WINDOW_COUNTS` | 64 码 | 启动/Reset 后武装及 K4 受控恢复的近竖直有效窗口（约 ±5.2°；必须 ≥1） |
| `STATE_ALPHA_MAX_GAP_MS` | 10 拍 | ADC 缺失 N 拍时实际间隔 N+1 拍；阈值按 min(N+1,10)×0.1 rad 放大 |
| `STATE_THETA_SPEED_WINDOW_MS` | 10 ms | 横杆速度滑动窗口（1..32） |
| `STATE_THETA_MAX_SPEED_COUNTS_PER_MS` | 12 码/ms | 编码器单拍异常尖峰阈值（25GA370 空载≈4.2 码/ms） |
| `STATE_THETA_DOT_LPF_CUTOFF_HZ` | 20 Hz | 横杆角速度一阶低通截止 |
| `STATE_ALPHA_DOT_LPF_CUTOFF_HZ` | 20 Hz | 摆杆角速度一阶低通截止 |
| `STATE_TIMING_PROFILE_ENABLE` | 0 | 1=启用 DWT 周期计数（默认关闭，不影响状态） |
| `STATE_STATUS_...` / `STATE_VALID_...` | — | 诊断/有效性位，见第 3 节 |

## 3. 有效性、异常与盲区处理

### 3.1 快照与位定义

`State_GetSnapshot(State_Snapshot_t *out)` 在短临界区内复制四个 `float`、`sample_count`、`valid_mask`、`status` 和可选 DWT 周期计数。**只有 `valid_mask` 对应位为 1 时，该状态值才可用**；通道无效时结构体中的数值保持上一次值（初始化/Reset 后为 0），不要仅凭数值判断。

| valid_mask 位 | 含义 | 何时有效 |
|---|---|---|
| `STATE_VALID_THETA` | theta 可用 | 已初始化且未因编码器尖峰锁存；每拍由 Location 重算 |
| `STATE_VALID_THETA_DOT` | theta_dot 可用 | 速度窗口填满且未锁存，首个完整窗口后有效 |
| `STATE_VALID_ALPHA` | alpha 可用 | ADC 当前拍成功、在有效区、已武装、未锁存 |
| `STATE_VALID_ALPHA_DOT` | alpha_dot 可用 | alpha 已连续两个有效样本且未锁存 |

`STATE_VALID_ALL` 为四位全有效；`State_IsFullyValid()` 等价判断。

| status 位 | 类型 | 含义 |
|---|---|---|
| `STATE_STATUS_ADC_SAMPLE_INVALID` | 当拍 | Pendulum 的 ADC 采样失败/超时；alpha/dot 无效，theta 不受影响 |
| `STATE_STATUS_ALPHA_NOT_ARMED` | 当前 | 启动/Reset 后还未在近竖直窗口武装；alpha/dot 无效 |
| `STATE_STATUS_ALPHA_BLIND_LATCHED` | 锁存 | 检测到 ADC 靠轨（盲区边界）；需 State_Reset |
| `STATE_STATUS_ALPHA_ENVELOPE_LATCHED` | 锁存 | `|alpha| > 150°` 工作包络；需 State_Reset |
| `STATE_STATUS_ALPHA_JUMP_LATCHED` | 锁存 | 相邻有效样本变化超过阈值（盲区跳变/异常冲击）；需 State_Reset |
| `STATE_STATUS_THETA_SPIKE` | 锁存 | 编码器单拍增量超 12 码/ms；theta/dot 锁存无效；需 State_Reset |

`STATE_STATUS_REINIT_REQUIRED` 是所有需 `State_Reset()` 的锁存位并集（alpha 三类 + theta 尖峰）。

### 3.2 启动/复位近竖直武装窗口

上电或 `State_Reset()` 后，`alpha` 不会接受任意位置的第一拍；必须先在 `CENTER_ANGLE ± 64` 码（约 ±5.2°）窗口内采到有效 ADC，才 `armed` 并建立第一拍 alpha。`STATE_STATUS_ALPHA_NOT_ARMED` 指示等待状态。

目的：若摆杆自然下垂在盲区，抽头浮空到中值（同款套件参考实测约 1883 码，看似正常），它通常落在窗口外，因此不会被当作“竖直”初值；人把摆杆扶到竖直窗口后，下一拍即可正常输出。窗口内还需要第二拍才有 alpha_dot。

**这是缓解，不是绝对判据**：盲区浮空值若恰好落在 ±64 码内，仍可能被误武装。因此：

- 正常采集必须**上电时摆杆在竖直/有效区**，或扶到竖直窗口等待 armed；不能把摆杆垂着上电后直接相信 alpha 有效。
- 同款套件参考盲区浮空值约 1883（距 2010 约 127 码，落在 ±64 窗口外）；**本机盲区浮空值尚未实测**。若实测浮空值落在 `2010±64` 内，应减小窗口或加硬件偏置，不要依赖默认值。
- 若真实盲区浮空电压靠近中心，建议硬件在 PB0 加适当的偏置/下拉（使抽头开路时强制到轨），并用实测确定窗口/包络。本阶段不改硬件。
- 该窗口必须为正、不可关闭；K4 受控恢复也使用同一窗口，保证只能在近竖直姿态清除 State 异常。

### 3.3 盲区：硬件事实、检测与局限

1. 传感器是约 **333° 有效行程**的电位器，自然下垂方向正对约 **27° 盲区**；抽头经过盲区时开路，ADC 悬空并受滤波电容影响，读数可能漂到中值。江协硬件测试说明指出：摆杆竖直向下时 AD 值无意义，且会缓慢向 2048 靠近。第三方同款套件实测盲区浮空值约 1883，90 秒稳定不漂，与竖直读数 2086 只差约 203 码——**“稳定”不代表“有效”**。
2. 状态层采用三层检测：
   - **靠轨保护**：`raw <= 8` 或 `raw >= 4087` 立即锁存盲区（`BLIND_LATCHED`）。
- **工作包络**：`|alpha| > 2.618 rad (150°)` 锁存（`ENVELOPE_LATCHED`）。摆杆从竖直向盲区倒下必先越过 150°；即使采样错过轨道窄带，或浮空值以低于跳变阈值的速度慢慢漂回中值，也会在进入盲区前被锁存。默认牺牲约 ±150° 以外至盲区边界的数据以换取安全。
   - **跳变判据**：相邻有效样本变化 > 100 rad/s × 0.001s = 0.1 rad（约 70.5 码）锁存（`JUMP_LATCHED`）；若连续缺失 N 个 ADC 采样，上一有效样本到恢复样本实际间隔为 **N+1 个采样周期**，阈值按 `min(N+1, 10)×0.1 rad` 放大（例如缺失 1 拍允许 0.2 rad、缺失 5 拍允许 0.6 rad、缺失 ≥9 拍封顶 1.0 rad），降低正常运动误锁存。
3. 一旦任一 alpha 锁存发生，后续即使 ADC 回到正常中段也**不会自动重新有效**。只有操作人员在 PID 停止且摆杆回到近竖直有效区后按下 K4（松手事件）才执行受控 `State_Reset()`；Reset 后下一拍 alpha 需在 ±64 码窗口重新武装，下一拍 alpha_dot 才有效。K4 不会启动电机。
4. **无法保证**：如果传感器实际有效轨道末端比标称更早、读数未经过靠轨/包络/跳变任一层且缓慢漂移，仍可能漏检；如果上电时浮空值恰落在武装窗口内，仍可能误武装。这些是单电位器无额外信号时的物理限制。文档、操作流程和硬件偏置是最后防线，不能把 State 有效位当安全认证。

### 3.4 ADC 采样失败/超时

- 当前拍 `Pendulum` 的 `angleValid` 为 0 → `STATE_STATUS_ADC_SAMPLE_INVALID`，alpha/dot 立即无效，theta 通道独立保持；不重新触发 ADC。
- 保留上一次有效 alpha 作为跳变基准，并记录连续缺失样本数 N；恢复首拍按 `min(N+1, MAX_GAP_MS)` 放大跳变阈值，只重建 alpha（dot 仍无效）；第二拍再恢复 alpha_dot。若恢复值跨间隙仍跳变超限，锁存 `JUMP`。
- ADC 完全失效时 alpha 永久无效，theta/theta_dot 仍可输出（但 `State_IsFullyValid` 为 false）。State 不会因 ADC 失败而停电机；控制层已有自己的 1ms 安全停机（原逻辑不变）。

### 3.5 编码器尖峰

- 当 `|Speed| > 12 counts/ms`（25GA370 空载约 4.2 counts/ms，留 2.8 倍余量）时，认为该拍增量异常：`STATE_STATUS_THETA_SPIKE` 置位并锁存，theta/theta_dot 无效、清空速度窗口，直到 K4 受控恢复（`State_Reset()` 成功）后才重新有效。
- 锁存原因是 `Location` 已由原 Encoder/Pendulum 逻辑累加该增量，State 不能修复被污染的 `Location`；所以不把下一拍 Location 当有效 theta。Reset 后 theta 会按当前 Location 重建；若尖峰是真实干扰，位置基准可能已偏移，需重新做 theta 零点标定或重启。
- 若正常运动单拍增量确实可能 >12 counts/ms（例如更高转速/改传动比），应在实物测量后提高该宏，而不是默默忽略锁存。

### 3.6 首次差分初始化

- alpha：首个有效样本仅设置基准；第二个样本才计算 alpha_dot 并用原始差分初始化 LPF。
- theta：速度窗口需填满 10 个样本；首个完整窗口用原始窗口平均初始化 LPF。
- ADC 失效/Reset/尖峰后重新走一遍，不会用旧速度跨越间隙制造尖峰。
- 受控 `State_Reset()` 不重置 `sample_count` 和 theta 零点标定，只清估计历史和锁存并解除 alpha 武装；它要求 PID 已停止、ADC 当前有效、摆杆近竖直，否则拒绝。

## 4. 参数标定方法

> 所有改动先备份/记录；每次改完重新编译烧录。标定不改变 PID 参数与已验证控制逻辑。标定前建议摆杆在安全区间内、电机限流或断电。

### 4.1 摆杆中值（已确认 2010）

`CENTER_ANGLE` 在 [other/Pendulum/Pendulum_Config.h](../other/Pendulum/Pendulum_Config.h)，当前为 **2010** 且实物已验证；State 直接使用它，不另设副本。若后续机械拆卸/更换传感器需重标定：手扶摆杆竖直，读取 OLED 左列 `Act`，多次平均后更新 `CENTER_ANGLE`；**不要用自然下垂/自由悬挂读数**（那是盲区，可能恰好是稳定假值）。

### 4.2 摆杆比例系数 `STATE_ALPHA_ADC_COUNTS_PER_RAD` 与方向

默认 704.6 counts/rad 来自 333° 有效行程标称值，是初始配置。建议用**两点法**在竖直附近工作区标定：

1. 手扶摆杆在竖直，记录 `raw0`（≈ `CENTER_ANGLE`=2010）。
2. 用量角器/靠尺把摆杆顺时针转一个已知角度 `θ_cal`（例如 30° = 0.5236 rad，远离盲区与包络）；保持稳定，记录 `raw_plus`。再逆时针转 `θ_cal`，记录 `raw_minus`。
3. 判断方向：
   - 若 `raw_plus > raw_minus` → `STATE_ALPHA_DIRECTION = +1`（与默认顺时针为正一致）；
   - 若 `raw_plus < raw_minus` → `STATE_ALPHA_DIRECTION = -1`（或检查传感器接线/安装；改符号需同步确认 theta/控制约定）。
4. 计算（取绝对值，抵消中心/方向）：
   ```text
   STATE_ALPHA_ADC_COUNTS_PER_RAD = |raw_plus - raw_minus| / (2 * θ_cal)
   ```
   例：`raw_plus - raw_minus = 737` 码、`θ_cal=30°=0.5236 rad` → 约 704 码/rad。
   也可单点：`|raw_cal - CENTER_ANGLE| / |θ_cal|`，但中心/手扶误差会直接进入比例，优先两点法。
5. 写入 `State_Config.h`，重建烧录；复核 `alpha(±θ_cal) ≈ ±θ_cal`（可用调试器或临时打印 `State_GetSnapshot`）。
6. 若手扶/量角精度有限，至少确认 ±30° 或 ±45° 内 alpha 比例误差可接受；避免用盲区下垂读数做任何标定。

**333°/27° 是标称值**：不同批次/安装可能略差；比例只用于物理量换算，不改 PID。

### 4.3 横杆方向、零点与 408 计数

- 编码器一圈应使 `Location` 变化 408、`theta` 变化 2π（默认连续角）；如不符，检查 `STATE_ENCODER_COUNTS_PER_REV` 或机械传动。
- 顺时针转横杆，`Location` 应增加；若相反，将 `STATE_THETA_DIRECTION=-1`（或检查编码器接线）。控制侧 K2 正转方向以已验证 PID 为准，State 的正负只影响状态符号；**若要改 theta 符号，务必确认训练/模型约定一致**。
- 零点：默认上电位置。把横杆放在参考位置后调用 `State_CalibrateThetaZero()`（可在调试器/后续串口中调用）；只改 State 内部零点，不影响控制目标。该零点在 `State_Reset()` 后保留。
- wrap：如需要 `[-π,π)` 周期角，将 `STATE_THETA_WRAP_ENABLE` 置 1；默认连续角更便于观察多圈。

### 4.4 速度滤波、窗口与异常阈值

| 参数 | 调大/调小的效果 | 建议 |
|---|---|---|
| `STATE_THETA_SPEED_WINDOW_MS` | 增大→编码器量化噪声更小、延迟更大；减小反之 | 默认 10ms（1.54 rad/s/计数）；若需更快响应可试 5ms，但噪声/延迟需实物权衡 |
| 两个 `*_LPF_CUTOFF_HZ` | 降低→更平滑、相位延迟更大；提高→更快、噪声更大 | 默认 20Hz；可按数据记录（阶跃/正弦响应）调整；0 关闭低通 |
| `STATE_THETA_MAX_SPEED_COUNTS_PER_MS` | 降低→更易锁存尖峰；提高→容忍更快运动 | 默认 12，>2.8×空载最大；实际最高转速变化后再改 |
| `STATE_ALPHA_MAX_RATE_RAD_S` | 降低→更易锁存跳变；提高→容忍更大角速度/冲击 | 默认 100 rad/s；做摆动/撞击采集时可适度提高，但盲区检测仍靠包络/靠轨 |
| `STATE_ALPHA_VALID_ENVELOPE_RAD` | 降低→更早锁存、有效范围更小；提高→保留更大角度但更接近盲区 | 默认 150°；若只需倒立平衡可降至 90~120°；设为 0 关闭包络（不建议） |
| `STATE_ALPHA_ARM_WINDOW_COUNTS` | 增大→更易武装/K4 恢复、更易误接受盲区浮空；减小→要求更接近竖直 | 默认 64 码；用于武装和 K4 受控恢复；若浮空值接近中心，减小窗口或加硬件偏置 |
| `STATE_ALPHA_ADC_RAIL_GUARD` | 增大→更早判触边，牺牲端部有效区 | 默认 8；若实测轨道末端在 ~20 码，可增至 32 并标定 |
| `STATE_ALPHA_MAX_GAP_MS` | 增大→更长 ADC 中断后仍按 N+1 时间放宽阈值；减小→更严格 | 默认 10（实际间隔封顶 10 拍=1.0 rad）；太大会增加跨间隙盲区漏检概率，不建议过大 |

调节后重新编译，用下面方法检查状态数值和有效性；不要用改滤波/阈值来掩盖编码器/传感器硬件问题。

### 4.5 上电/Reset 操作规程（重要）

1. 上电前把摆杆扶到竖直/安全有效区；不要垂放在盲区后直接开始采集。
2. `State_Init()` 后等待至少 10~11 个 1ms 采样（theta_dot 窗口填满；alpha_dot 第 2 拍起有效）；通过 `valid_mask` 确认四个通道。
3. 若发生盲区/包络/跳变/尖峰锁存（`status & STATE_STATUS_REINIT_REQUIRED`），先停止 PID（按 K1）并停止采集；不要自动解除锁存。操作人员把摆杆扶到近竖直有效区（`CENTER_ANGLE ±64` 码）并确认当前 ADC 有效后，**按下并松开 K4**。`State_Reset()` 内部会校验 `RunState==0`、`angleValid==1`、角度在窗口内；任一不满足则返回 false、保持锁存不变。成功后下一拍 alpha 重新武装，再下一拍 alpha_dot 有效；K4 不会启动电机或点亮 LED。
4. 真实进入盲区时 PID 仍按其原安全窗口（1510~2510）停机；State 不会更早停电机。需要数据采集脚本/后续程序根据 State 有效性停止记录或触发自己的安全动作。

### 4.6 K4 受控恢复（K4 = PA12，松手触发）

- K1/K2/K3 行为不变；原程序未使用的 K4 现在用于 **State 异常恢复**。K4 只在 `main.c` 主循环收到键码 4 时调用 `State_Reset()`。
- `State_Reset()` 是**受控恢复**，返回 bool；只有同时满足以下条件才执行并返回 true：
  1. PID 停止：`RunState == 0`（运行中按 K4 无效，不会停 PID）；
  2. 当前 ADC 采样有效：最近 1ms 转换成功；
  3. 摆杆位于近竖直有效测量区：`|Angle - CENTER_ANGLE| <= STATE_ALPHA_ARM_WINDOW_COUNTS`（默认 ±64 码≈±5.2°）。
  “操作人员确认”由停机后主动按 K4 完成；系统同时做角度/有效/停机门限，避免误触或在盲区/运行中清除故障。
- 成功时只清除 State 的估计历史、alpha/theta 锁存并解除 alpha 武装；**不改变 `RunState`、LED、PID 参数，不调用电机，不自动启动**。下一拍仍要近竖直样本重新武装 alpha；若条件不满足（包括仍锁存时处于盲区浮空值/非竖直区），K4 不会解锁。
- K4 与 K1/K2/K3 一样是 20ms 扫描、松手产生键码；按住不松不会触发。若当前没有异常锁存，停机且竖直时按 K4 也会重置估计器历史（短暂等待重新武装），属正常维护行为。

## 5. 线程安全与实时性

### 5.1 并发模型

- `State_Update1ms()` 只在 TIM1 1ms 中断中、`Pendulum_Update1ms()` 之后运行；写内部状态不需要再加锁（ISR 不可重入/不被同级抢占）。
- `State_GetSnapshot()`、`State_Reset()`、`State_CalibrateThetaZero()`、`State_IsFullyValid()` 用 `Critical_Enter/Exit`（保存/恢复 PRIMASK）保护，可从主循环调用；嵌套调用安全（`Pendulum_GetSnapshot` 也在内部使用同一临界区）。
- `State_Update1ms()` 读取 `Pendulum_GetSnapshot()`、`Speed` 也位于同一临界区；它不直接读外设寄存器。
- `s_*` 静态量非 `volatile`：仅在 ISR 写、主循环在临界区内读；`Critical_Enter` 的 CMSIS `__disable_irq` 带内存屏障，快照不会读到半更新状态。若未来把更新移到主循环或第二个中断，需要重新评审。
- `State_Reset()` 现在在临界区内再次校验 PID 停止、ADC 有效、近竖直窗口；不满足时返回 false 且不改任何状态。它不会调用驱动、不会启动电机或修改 `RunState/LED/PID`；`State_CalibrateThetaZero()` 同样只改 State 零点。

### 5.2 对 1ms / 5ms / 50ms 的影响

- `Timer.c` 仍只定义一个 `HAL_TIM_PeriodElapsedCallback`：先调用原有 `Pendulum_Update1ms()`，**之后**才调用 `State_Update1ms()`。5ms/50ms 分频、PID 计算顺序、电机输出、OLED 界面与参数均未改变。
- State 路径无阻塞：不调用 HAL、OLED、串口、ADC/编码器、动态内存；`exp` 只在 `State_Init()` 计算滤波系数（编译器可常量折叠）。1ms ISR 内只有快照复制、整数运算和软浮点运算（F103 无 FPU）。
- 在 Release `-Os` 下，`State.c` 目标文件 `text≈1,476 B`，其中 `State_Update1ms≈0x3B8 B`、约 312 条静态指令；运行时最多调用约 22 次软浮点辅助函数（具体分支依赖有效性），加一次 `Pendulum_GetSnapshot`，粗略估计 **约 1.5–3k CPU 周期（72MHz 下约 20–40µs）**，远小于 1ms。**这是静态估算，未在目标板上用 DWT 实测。**
- 影响是 1ms 中断总占用增加；只要总 ISR 时长 <1ms，5ms/50ms 的节拍与相位不变。请用 DWT 配置或示波器确认实际值；若启用 `STATE_TIMING_PROFILE_ENABLE=1`，`State_Init()` 会打开 DWT CYCCNT，快照的 `update_cycles_last/max` 给出实测周期数（默认关闭，字段恒 0）。
- 状态采集放在控制之后，因此即使 State 耗时，最坏情况影响的是“下一拍开始时间”，不会把本拍 5/50ms 控制运算往后推；但仍必须保证 ISR 总时长 <1ms。

### 5.3 如何读取/验证

```c
#include "State.h"

State_Snapshot_t s;
State_GetSnapshot(&s);

if ((s.valid_mask & STATE_VALID_ALL) == STATE_VALID_ALL)
{
    /* 四维状态（顺序建议 [theta, theta_dot, alpha, alpha_dot]） */
    float x[4] = { s.theta, s.theta_dot, s.alpha, s.alpha_dot };
    (void)x;
}
if ((s.status & STATE_STATUS_REINIT_REQUIRED) != 0U)
{
    /* 停止采集；PID 停止且操作人员把摆杆扶到竖直有效区后按 K4。
     * K4 路径会调用受控的 State_Reset()：
     *   - 仅在 RunState==0、ADC 有效且 Angle 在 ±64 码窗口内时返回 true；
     *   - 不会自动解除锁存，也不会启动电机。 */
}
```

本阶段不添加串口/上位机消费者，因此正常固件中不会主动输出 State；可在调试器中：
- 在 `Timer.c` 的 `State_Update1ms()` 调用后打断点，查看 `Pendulum`/State 结构；
- 或临时在 `main()` 里把 `State_GetSnapshot()` 结果写入全局变量/调试器 Watch（验证后删除，不改变模块）；
- 启用 `STATE_TIMING_PROFILE_ENABLE=1` 后读取快照 `update_cycles_*`（需全局变量/调试器可见；本次未在实物上测量）。profile=1 的整工程临时 Release 构建已通过（0 警告），只证明代码可链接；DWT 计数与真实耗时未验证。

## 6. 修改清单

### 新增

- `other/State/State_Config.h`：全部状态参数、符号、周期、滤波、盲区/包络/武装/尖峰/间隙阈值及编译期检查。
- `other/State/State.h`：状态结构、有效/诊断位、API 与使用约束。
- `other/State/State.c`：theta/alpha 换算、窗口/低通、首次差分、盲区/包络/跳变/尖峰锁存、武装、间隙恢复、线程安全快照、可选 DWT 计时。
- `tests/host/test_state.c`：243 项状态、异常与受控恢复回归测试（与 `Pendulum.c`/`PID.c` 集成）。
- `docs/state.md`：本文件。

### 修改（增量、未改变原控制逻辑）

| 文件 | 修改 |
|---|---|
| `Core/Src/main.c` | USER CODE 增加 `#include "State.h"`，在 `Pendulum_Init()` 后、`Timer_Init()` 前调用 `State_Init()`；主循环键码 4（K4）调用受控 `State_Reset()`；K1/K2/K3、OLED 与其余代码未动 |
| `other/Timer/Timer.c` | 增加 `#include "State.h"`；在 `Pendulum_Update1ms()` 之后调用 `State_Update1ms()`；未改原控制调用顺序/周期 |
| `CMakeLists.txt` | 加入 `other/State/State.c` 与 `other/State` 包含路径 |
| `tests/host/README.md` | 新增 State 测试运行方法、覆盖项与计数 |
| `README.md`、`docs/modules.md`、`docs/differences.md`、`docs/risks.md`、`docs/build.md`、`docs/verification.md`、`docs/hardware-test.md` | 第二阶段状态模块、验证状态、风险与数据更新 |
| `firmware/*` | 重新编译并更新带 State 的 Release 镜像与 SHA-256 |

### 明确未修改

- `other/Pendulum/Pendulum.c/.h`、`other/PID/PID.c/.h`、`other/Motor/`、`other/PWM/`、`other/Encoder/`、`other/AD/`、`other/RP/`、`other/Key/`、`other/LED/`、`other/OLED/`、`other/Serial/`、`other/Timer` 的既有控制逻辑（只加 State 调用；K4 读取沿用原 Key 驱动）。
- PID 参数、算法、5ms/50ms 周期、K1/K2/K3 语义、OLED 界面、LED 行为、引脚配置、`.ioc`、CubeMX 生成外设配置。
- 没有新增 FreeRTOS、上位机协议、强化学习训练/推理算法、自动起摆。

## 7. 编译与回归验证

最终验证结果（详见 [build.md](build.md) 与 [verification.md](verification.md)）：

- Release clean build：成功，0 警告/错误；Flash **33,924 B / 65,536 B（51.76%）**，RAM **7,584 B / 20,480 B（37.03%）**。详见 `docs/build.md`。
- Debug clean build：成功，0 警告/错误。
- 主机测试：`test_pendulum` 150 项 + `test_state` 243 项，共 **393 项检查，0 失败**（TCC 0.9.27 主机端，桩 HAL）。新增测试覆盖缺失单拍/多拍/封顶边界的 N+1 阈值，以及 K4/State_Reset 的停机和近竖直门限。
- 逐项静态审查已覆盖：单位/符号/缩放、窗口/滤波、首次差分、ADC 失效、盲区靠轨/包络/跳变/武装、编码器尖峰、间隙阈值缩放、快照/临界区、与 Pendulum/Timer 集成顺序、DWT 代码（`STATE_TIMING_PROFILE_ENABLE=1` 已完成整工程临时构建，未测实物周期）。
- **未在实物上验证本阶段新增代码**；用户已确认第一阶段 PID 固件可稳定倒立且中值 2010。Stage 2 上板前请：
  1. 确认 `alpha` 在竖直处接近 0（±5.2° 内 armed），旋转已知角度验证比例/符号；
  2. 确认横杆一圈 408 计数、theta/theta_dot 符号与数值；
  3. 手动进入盲区观察 `valid_mask`/`status` 锁存；停止 PID、扶到竖直后按 K4 验证受控恢复，并验证运行中/非竖直/ADC 失效时 K4 不解除锁存、不启动电机；
  4. 启用 DWT 测量 `update_cycles_max`，确认 ISR 总时长与 5ms/50ms 控制仍稳定；
  5. 观察开环/受控倒立时 State 数据，不把 State 无效数据送入后续网络。

## 8. 已知风险与未验证项

1. **启动盲区不可辨识**：单电位器无额外信息；若上电时浮空值恰落在 ±64 码武装窗口或靠近中心，仍可能误武装。必须按第 4.5 节操作，必要时加硬件偏置电阻。
2. **包络/靠轨/跳变是启发式**：默认 150° 包络能捕获从竖直向盲区倒下的常见路径，但不能保证所有机械/传感器容差情况；若轨道末端比标称更早或浮空值接近中心，可能漏检。工作包络会牺牲约 ±150° 以外至盲区边界的数据；若做摆动/大角度采集需按实测调整配置并复核。
3. **State 未联锁控制**：即使 `REINIT_REQUIRED`，现有 PID 仍可能运行；K4 只在 PID 已停止且摆杆处于竖直窗口时清除 State 锁存，不会停 PID/启动电机。上层必须停止采集/处理，并在后续安全联锁变更前保持硬件急停。
4. **标称比例 704.6 需实物两点标定**；比例/方向错误会让数值不可用或符号相反。
5. **滤波/窗口延迟**：默认 10ms 窗口+20Hz LPF 为噪声/延迟折中；未对实际 RL 训练效果评估，后续可按数据调整。
6. **耗时未实测**：20–40µs 为静态估算；需 DWT 实测，并确认启用 profile 后的额外开销不影响控制（profile 默认关闭）。
7. **编码器尖峰后果**：theta 锁存时 `Location` 可能已被污染；State_Reset 后 theta 会按当前 Location 重建，无法恢复尖峰前的真实位置；需重新零标定或重启。
8. **临界区与嵌套**：当前设计安全依赖“只在 TIM1 回调中先 Pendulum 后 State”的顺序；若后续把 `State_Update1ms` 挪到主循环或增加中断调用需重新评审。
9. **DWT profile 未实测**：整工程临时构建通过，但未在板上验证计数与开销。
10. **State 消费者未接入**：本阶段无串口/上位机/神经网络消费者，调试方式见 5.3；实际读取时务必检查 `valid_mask`，不要仅用数值。

完整硬件/第一阶段背景风险见 [risks.md](risks.md)。

## 9. 参考

- 江协科技：PID 综合测试程序硬件测试说明（编码器 408 计数/圈、ADC 顺时针 0→4095、竖直向下为盲区且 AD 向 2048 漂移）：<https://www.jiangxiekeji.com/problem/pid-1.html>
- 同套件角度传感器（SV01A103AEA01R00，标称 333° 有效行程/约 27° 盲区、盲区浮空约 1883 的实测记录）：<https://github.com/yuheng-null/STM32-PID-Pendulum>（`docs/angle.md`）

以上外部资料仅用于确定初始标称比例和盲区风险，最终以本机实物标定和实测为准。
