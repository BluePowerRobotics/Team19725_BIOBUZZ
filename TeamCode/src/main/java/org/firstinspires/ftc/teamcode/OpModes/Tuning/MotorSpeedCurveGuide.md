# 底盘电机速度曲线排查（Tune Motor Curve）

用于排查「底盘电机不一致」：前进/后退停止瞬间向一侧微偏、左右平移画弧等问题的排查工具。
对应 OpMode：`MotorSpeedCurveTuner`（Driver Station 名称 **`Tune Motor Curve`**，分组 `Tuning`）。

> 本工具与飞轮标定无关，单独放在 `OpModes/Tuning/` 下，属于底盘驱动排查。

---

## 1. 目的

一次只给**一个**电机加电，按 `静止 → 满功率 → 断电` 记录速度曲线，得到该电机的：

| 指标 | 含义 | 用途 |
|---|---|---|
| `vSteady` | 满功率段末尾稳态速度均值 (tick/s) | 比较 4 个电机的**极速差异** |
| `steadySd` | 稳态窗口内的速度标准差 | 判断读数是否稳定、是否量化台阶主导 |
| `vMax` | 满功率段内最大速度 | 看冲高/尖峰 |
| `tau63` | 加电后首次达到 63.2% 稳态速度的时间 (s) | 起速快慢（一阶时间常数） |
| `t90` | 加电后首次达到 90% 稳态速度的时间 (s) | **起速时间差异**的主判据 |
| `tBrake` | 断电后速度降到 `max(5%·vSteady, 1 tick/s)` 的时间 (s) | **制动能力差异**（与停车微偏直接相关） |
| `decelAvg` | `(v断电 - 阈值) / tBrake` | 平均减速度（端上遥测显示） |
| `decelFit` | 制动段线性拟合减速度 (tick/s²) | 离线脚本额外给出，比平均值更稳 |

---

## 2. 硬件准备与接线

1. **编码器线**：被测电机需接上编码器线——电机编码器口 → 该电机所在 Hub 端口对应的编码器口。
   程序用 `RUN_WITHOUT_ENCODER` 开环输出功率（**不启用 Hub 内置速度环**），编码器只用于读
   `getVelocity()` / `getCurrentPosition()`。
2. **垫高机器人**：被测轮必须悬空、自由转动（无地面摩擦、无负载）。
3. **一次只测一个电机**：其他电机保持断电；手离开轮子。
4. **电池**：同一轮对比尽量用同一块电池、相近电量（母线电压 `vbus` 每行都记，可事后核对）。

---

## 3. 操作流程

1. 运行 `Tune Motor Curve`（OpMode 名，非类名）。
2. 在 **FTC Dashboard → Config → MotorSpeedCurveTuner** 里把 `motorName` 改成被测电机在
   Robot Configuration 里的名字（本车驱动电机名：`fL` / `bL` / `fR` / `bR`，默认 `fL`）。
3. 按 **START** 自动跑一次：`静止基线 → 满功率 → 断电`，结束后遥测显示结果与 CSV 路径。
4. 换下一个电机：在 Dashboard 改 `motorName` → 按 **A** 重跑（无需重启 OpMode）。
5. **按住 X**：立即断电中止本次测试。
6. 四个电机逐一跑完后，把 RC 里 `tuning/` 目录下的 `motor_*.csv` 全部拷回电脑：

```bash
adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/tuning ./motor_data
```

### 拿不到 RC 文件时：用 FTC Dashboard → Logging 录曲线

`dashboardLog=true`（默认）时，OpMode 会把**每个采样点**实时发布成同名遥测键
`t / phase / power / velocity / position / current / vbus`（还有测试结束后的汇总键）。步骤：

1. FTC Dashboard 左侧打开 **Logging** 面板，先点 **Start**（务必在按 START / A 之前开始）；
2. 跑 `Tune Motor Curve`（按 START 或 A）；
3. 测试结束后点 **Stop**，下载/导出日志 CSV（文件名形如 `Tune Motor Curve ...csv`）；
4. 直接用同一个脚本分析这份 CSV —— 脚本会自动忽略 `time` 等非数值列、只取曲线列并按 `t` 去重：

```bash
python tools/tuning/analyze_motor_curves.py "Tune Motor Curve 2026-xx-xx xx_xx_xx.csv"
```

> 只会导出一组汇总数字（vSteady / tau63 / vMax …）、没有 `t` 与 `velocity` 曲线列的日志
> 会被脚本跳过 —— 那通常是 Logging 在测试**之后**才开始的，重录一次即可。

---

## 4. 可调参数（Dashboard → Config → MotorSpeedCurveTuner）

| 参数 | 默认 | 说明 |
|---|---|---|
| `motorName` | `fL` | 被测电机在 Robot Configuration 中的名字；**A 重跑时重新读取**，可热改 |
| `power` | `1.0` | 加电功率（满速 ±1.0，负值=反转）。前进/后退各测一遍可对比方向差异 |
| `idleSec` | `0.5` | 静止基线时长 (s)：先确认编码器读数为 0 |
| `accelSec` | `3.0` | 满功率加速 + 稳态记录时长 (s) |
| `steadyWindowSec` | `0.5` | 取稳态均值的窗口 (s)，位于满功率段**末尾** |
| `brakeSec` | `3.0` | 断电后制动/滑行记录时长 (s) |
| `useBrake` | `true` | 断电零功率行为：`true`=BRAKE（与底盘一致，`MecanumDrive` 用 BRAKE）；`false`=FLOAT（纯滑行） |
| `dashboardLog` | `true` | 每个采样点把曲线键实时发布到 Dashboard 遥测（供 Logging 导出 CSV）；不需要实时遥测时置 `false` 可让采样更快 |

> 全部参数在按 A / 按 START 开始时读取，运行期修改在**下一次测试**生效。

---

## 5. CSV 输出

每次测试写一个文件，RC 外部存储：

```
<RC 外部存储>/tuning/motor_<电机名>_<时间戳>.csv
```

格式（与 `Tune6.x` 同一套 `TuningLogger`）：

```
# motor speed curve: rest -> power -> stop
# motorName=fL power=1.000 idleSec=0.500 accelSec=3.000 steadyWindowSec=0.500 brakeSec=3.000 useBrake=true
# columns: t(s),phase(0=idle,1=powered,2=stopped),power,velocity(tick/s),position(tick),current(A),vbus(V)
t,phase,power,velocity,position,current,vbus
0.0000,0,0.0000,0.00,0,0.000,12.80
...
# --- power on ---
...
# --- power off ---
...
# RESULT motor=fL power=1.000 vSteady=... vMax=... tau63=... t90=... tBrake=... decelAvg=... steadySd=...
```

- 以 `#` 开头的是注释（含本次参数与结论），解析时跳过；
- `t` 为测试开始后的统一时间轴（**整次测试单调递增，不重置**）；阶段由 `phase` 列区分；
- `velocity` 为 `DcMotorEx#getVelocity()`（带符号，分析取绝对值）；`position` 为 `getCurrentPosition()`；
- `current`、`vbus` 仅为诊断列（Hub 不支持时记 0）。

---

## 6. 离线对比分析

```bash
# 分析一个目录（里面放 4 个电机的 motor_*.csv）
python tools/tuning/analyze_motor_curves.py ./motor_data

# 只出报告、不出图
python tools/tuning/analyze_motor_curves.py ./motor_data --no-plot

# 调整制动判据（默认 5%·vSteady，绝对下限 1 tick/s）
python tools/tuning/analyze_motor_curves.py ./motor_data --stop-frac 0.05 --stop-abs 1.0
```

产物（在输出目录，默认同输入目录）：

| 文件 | 看什么 |
|---|---|
| `motor_compare_report.txt` | 指标总表 + 多电机离散程度（带宽%）+ 读数提示 |
| `motor_compare_velocity_accel.png` | 加速曲线叠图（|v| vs 加电后时间，圆点=t90） |
| `motor_compare_velocity_brake.png` | 制动曲线叠图（|v| vs 断电后时间，方块=停下点） |
| `motor_compare_steady_speed.png` | 稳态速度条形对比（误差条=稳态σ） |
| `motor_compare_rise_time.png` | 起速时间对比（tau63 / t90） |
| `motor_compare_brake_time.png` | 制动时间对比 |
| `motor_compare_decel.png` | 制动减速度对比 |
| `motor_compare_normalized_accel.png` | 归一化加速曲线（v/vSteady） |
| `motor_compare_normalized_brake.png` | 归一化制动曲线（v/vAtOff） |

判读方法见 [`tools/tuning/PLOT_GUIDE.md`](../../../../../../../../../../tools/tuning/PLOT_GUIDE.md) 的「电机曲线」一节。

---

## 7. 怎么用它判断「是不是驱动（电机）问题」

1. **逐个电机跑完**（fL / bL / fR / bR，`useBrake=true`、`power=1.0`）。
2. 看报告「多电机离散程度」：
   - `vSteady` 带宽 > 10%（经验带）→ **极速不一致**，电机个体/机械阻力/供电有问题；
   - `t90` 带宽 > 30% → **起速时间不一致**（静摩擦、转动惯量、齿轮箱卡滞差异）；
   - `tBrake` 带宽 > 30% → **制动能力不一致**，这正是「停车瞬间微偏」的典型来源。
3. **区分「电机个体」还是「端口/供电」**：把两个可疑电机**对调端口**重测；
   若曲线跟着电机走 → 电机个体/齿轮箱；若跟着端口走 → Hub 端口/供电/线缆。
4. **BRAKE vs FLOAT 对照**：同一电机 `useBrake=false` 再测一遍。
   - FLOAT 下差异大 → 机械阻力/齿轮箱个体差异；
   - 仅 BRAKE 下差异大 → 电气制动（反电动势/供电回路）差异。
5. **前进/后退各测一遍**（`power=+1.0` 与 `-1.0`）：若某方向起速/极速异常，指向单向机械卡滞或接线。
6. **带载复测**：悬空测的是电机+齿轮箱本身；装车带载的差异可能放大，
   最终确认可在轮子承重状态下复测（此时制动时间会明显变长，只比较相对差异）。
7. 若速度/位置列全程为 0，报告会标记 `no-encoder` —— 先检查编码器线是否接到该端口、
   电机是否真的转动，否则该次数据无效。

> 参考：`MecanumDrive` 对四个驱动电机统一设 `BRAKE`，所以底盘停车微偏时（`power=0`）
> 比较 `useBrake=true` 的 `tBrake / decelFit` 最有代表性。

---

## 8. 注意

- **不要在真实地图上站立测试**：必须把被测轮垫空，避免小车意外移动。
- 测试结果只用于排查，不参与任何比赛/自动逻辑。
- `motorName` 必须与 Robot Configuration 完全一致，否则 OpMode 会提示找不到电机，不会写 CSV。
- 测完后把 `motorName` 改回默认值，避免误操作。
- 每次测试只给一个电机加电；若测试中途按 X 或松开 START，CSV 会标记 `ABORTED`，该次数据不可用于对比。
