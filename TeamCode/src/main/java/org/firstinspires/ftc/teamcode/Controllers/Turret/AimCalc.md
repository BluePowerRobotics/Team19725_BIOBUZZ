# 自动瞄准计算流程与标定参数

> 本文描述当前代码（`Turret` / `Shooter` / `YawController` / `AimGeometry`）的自动瞄准完整链路。
> 坐标系：场地系 x 为车体 0 rad 时的前进方向、y 为车体左侧；车体系 x 车头、y 车体左侧；
> heading / yaw 逆时针为正，单位 rad（文中另注明 deg 的除外）。
> 长度单位：英寸 (in)。
>
> **结构前提**：`Turret` 是**单侧炮台**类，一台机器人持有两个实例
> `turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG)` 与
> `turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL)`。每实例持有
> 1 个 `YawController`（1 个平转舵机 + 1 个绝对编码器）+ 1 个 `Shooter`（飞轮、俯仰舵机、扳机舵机）。
> 两侧平转**完全独立**，各按"本炮台 → 球门两端点"的角平分线瞄准。

---

## 1. 总览

```
RobotPosition (融合位姿 pose + 球门点 goal)   ← 两侧共用同一数据源
        │
        ├─► turretBig   .update(allowFire, preload, forceRelease)   （Side.BIG）
        └─► turretSmall .update(allowFire, preload, forceRelease)   （Side.SMALL）
                 │  （以下流程在每侧实例内独立执行一遍）
                 ├─ 有效性闸门：pose / goal 有限？
                 ├─ 平分线解算：AimGeometry.bisectorToGoalYaw(
                 │       pose, 本侧炮台地面位置, goal, HypParams.GoalHalfWidthIn, FIELD_CENTER)
                 ├─ 射程 d：沿 heading + targetYaw 与球门前沿 x = goal.x 求交
                 ├─ Shooter.solveAtRange(targetYaw, d) → {yaw, range, pitch, speed, rangeValid}
                 ├─ yawController.update(targetYaw) → yawReady（舵机位置直写 + 编码器判到位）
                 ├─ resolveTarget：forceRelease > 平转不可行(保持上一帧) > (allowFire && rangeValid) > 预载
                 ├─ shooter.updateMechanisms(speed, pitch) → mechReady
                 └─ TriggerGate.update(...) → 实际扳机 + 下降沿清球道计数
```

代码入口（`Turret` 实例方法，四个 `update` 语义不同，**不要混用**）：

- 自动瞄准：`boolean update(boolean allowFire, boolean preload, boolean forceRelease)`
- 自动参数辅助：`boolean updateAutoAssist()`（等同 `updateAuto(true, true, false, 扳机恒关)`）
- 直接下发（手动直驱 / 测试）：`boolean update(double yaw, double pitch, int speed, boolean trigger)`
- 收纳姿态：`boolean updateStow()` = `update(0, params.pitchMax, 0, false)`，**必须每帧调用**
- 手动瞄准：`boolean updateManual(double yawRate, double pitch, int speed, boolean trigger)`

每个实例各调一次；两个实例的返回值互相独立（大球 ready ≠ 小球 ready）。

---

## 2. 输入数据

### 2.1 位姿与球门

来自 `RobotPosition.getInstanceOrNull()`：

- `getPose2d()`：融合位姿 `pose = (x, y, θ)`；
- `getGoalPose()`：当前球门点（仅 x/y 有效，heading 忽略）。

球门选择逻辑（`RobotPosition`）：

- 先按队伍颜色选红/蓝；
- HIVE 抬升侧 = 打同侧：`AUDIENCE_UP → *AudienceUp`，`AUDIENCE_DOWN → *AudienceDown`；
- 从未观测到抬升侧时默认 `AudienceUp`，MIDDLE 且有历史时保持；
- 操作手可 `setManualGoalDown(...)` 手动指定。

球门当前值（`HypParams`，字段为准）：

| 球门 | 点 (x, y) |
|---|---|
| RedAudienceUp | (19.5, −12.75) |
| RedAudienceDown | (−19.5, −12.75) |
| BlueAudienceUp | (19.5, 12.75) |
| BlueAudienceDown | (−19.5, 12.75) |

> 注意：`HypParams` 上方注释仍写 17.7，实际字段是 **19.5**，改场地时以字段为准并同步注释。

球门开口建模：宽度 20 in、半宽 `GoalHalfWidthIn = 10.0`，开口为竖直平面，在俯视图中是直线
`x = goal.x`，端点 `E± = (goal.x, goal.y ± 10)`。**高度不参与解算**（无 z 量、无 TOF）。

### 2.2 发射器安装位置（车体系）

```java
Turret.RelPosBig   = new Vector2D(-2.362, -4.173);  // 大球，y<0 = 车体右侧
Turret.RelPosSmall = new Vector2D(-2.362,  4.567);  // 小球，y>0 = 车体左侧
```

构造时按 `Side` 选定：`turretBig` 用 `RelPosBig`、`turretSmall` 用 `RelPosSmall`，存为实例字段
`relPos`。地面投影（场坐标）：`p_s = p + R(θ)·rel`，`R(θ)` 为按 heading 的二维旋转
（`AimGeometry.shooterGroundPos`）。

两个实例的 `relPos` 不同，因此**同一球门点解出的两侧平转角不同**——这正是平分线按侧独立计算的原因。

### 2.3 瞄准策略：每侧独立平分线 + `AimMode` 只控制允许发射侧

**不存在"共享平转角"和"内收差角"**：两侧各自由 1 个舵机驱动、各自 1 个绝对编码器反馈，
平转目标完全独立计算（§3）。每侧都按自己到球门两端点的角平分线瞄准。

"哪一侧允许发射"由上层 `TeleOpMainBase` 的内部枚举 `AimMode {BIG, SMALL, BOTH}`（默认 `BOTH`）
决定，它**不再影响任何平转目标**，只折算成两个 `allowFire` 布尔量：

```java
allowedBig   = aimMode != AimMode.SMALL;
allowedSmall = aimMode != AimMode.BIG;
```

- 被允许的一侧：`allowFire=true`，机构与平转到位即扣扳机；
- 未被允许的一侧：`allowFire=false`，仍按自己的平分线瞄准、按预载规则驱动飞轮与俯仰，
  **扳机恒关**（连强制释放也不释放）。

按键（自动瞄准下，边沿触发）：GP2 `dpad_left → SMALL`、`dpad_right → BIG`、`dpad_up → BOTH`。
`AimMode` 的声明与切换都在
[TeleOpMainBase.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/CompetitionOpmode/TeleOpMainBase.java)，
`Turret` 里没有这个枚举。

> **自动阶段不再强制 SMALL**：`AutoAimAction` 与 `AutoTurretAimShootWithChassisAction` 直接给两侧
> 传不同的 `allowFire`——大球传 `false`（只预载），小球传"触发使能"；`ready` 取小球那一路，
> `firing = turretSmall.isFiring()`。大球照常指向自己的平分线、照常预载，只是不扣扳机。

---

## 3. 单侧平分线解算

### 3.1 通用方位与距离（`AimGeometry`）

$$
\beta=\operatorname{atan2}(y_g-y_s,\;x_g-x_s),\qquad
\psi=\operatorname{wrap}(\beta-\theta)\in(-\pi,\pi]
$$

`bodyYaw` 给出单点方位（手动 GOAL 模式等仍用到）；自动瞄准用的是下面的平分线。

沿射线到球门前沿：射线场地朝向 `φ = θ + ψ`，

$$
t=\frac{x_{goal}-x_s}{\cos\phi}
$$

`t ≤ 0`（射线背向球门）或 `|cos φ| ≤ 1e-6`（近乎平行）或非有限时返回 NaN
（`AimGeometry.rangeAlongRayToX`）。

### 3.2 平分线目标角（`AimGeometry.bisectorToGoalYaw`）

对**本侧**炮台（地面位置 `p_s`，取自该实例的 `relPos`）执行：

1. 端点：$E^\pm=(x_g,\; y_g \pm w_{goal})$，$w_{goal} = $ `HypParams.GoalHalfWidthIn = 10.0`；
2. 两条指向端点的单位向量（分母 $\lVert E^\pm-p_s\rVert \le 10^{-9}$ 时直接返回 NaN）：

$$
u^\pm=\frac{E^\pm-p_s}{\lVert E^\pm-p_s\rVert}
$$

3. 向量和与场地朝向：

$$
w=u^+ + u^-,\qquad
\varphi_{field}=
\begin{cases}
\operatorname{atan2}(w_y,\;w_x), & \lVert w\rVert > 10^{-4}\\[2pt]
\text{退化分支（见下）}, & \text{否则}
\end{cases}
$$

4. **180° 退化分支**：两端点方向恰好相反（炮台落在球门线段所在直线上，或球门半宽相对射程可忽略），
   取球门线段（沿 y 轴）的法向并选中指向**场地中心所在半侧**的一支：

$$
n=(1,0),\qquad
\text{若 } n\cdot\bigl(c_{field}-p_s\bigr)<0 \text{ 则 } n\leftarrow -n,\qquad
\varphi_{field}=\operatorname{atan2}(n_y,\;n_x)
$$

其中 `c_field = Turret.FIELD_CENTER = (0, 0)`（与 `HypParams` 场地原点一致）。点积恰为 0 时保持
`+n` 作为确定性兜底。

5. 折算成车体相对角（即本侧下发目标）：

$$
\text{yaw}_{target}=\operatorname{wrap}\bigl(\varphi_{field}-\theta\bigr)\in(-\pi,\pi]
$$

输入 `pose` / `turretPos` / `goalPose` 任一为 null 时返回 NaN。

物理含义：平分线让本侧炮口大致正对球门开口中心方向，但起点取**实际炮台位置**，
所以两侧解出的角度按各自的 `RelPosBig` / `RelPosSmall` 自然分化，不需要任何"内收差角"补偿。

### 3.3 射程、可行性与安全通路

```text
target = bisectorToGoalYaw(pose, turretPos, goal, GoalHalfWidthIn, FIELD_CENTER)
range  = rangeAlongRayToX(turretPos, heading + target, goal.position.x)
```

- **正常分支**（`target`、`range` 均有限）：`autoYawTarget = target`；
  `autoYawFeasible = |target| ≤ yawController.getYawRange()`（本侧 `bigYawRange` / `smallYawRange`，取绝对值；超出本侧范围时不发射）；
  `sol = Shooter.solveAtRange(target, range)`。
- **平转不可行分支**（平分线退化 → NaN，或射线背向球门面 / 平行 → NaN）：
  - 保持上一帧解算（`autoYawTarget` 取 `yawController.getTargetYaw()`，即不再下发新目标）；
  - `autoYawFeasible = false`，本帧**不发射**；
  - 机构继续沿用上一帧 `ShotSolution`；首帧无历史时用点解算 `shooter.solve(pose, goal, relPos)` 兜底
    （此时 `autoYawFeasible` 仍为 false，依然不发射）。
- **底盘瞄准模式**（`setChassisAimMode(true)`）：平转目标强制回 0、`autoYawFeasible = true`，
  由底盘负责对准，本侧只做俯仰/转速解算；**此时射程沿车头方向（`pose.heading`）计算**，
  不再沿平分线，保证 `solveAtRange` 的转速/俯仰与实际出弹射线一致。

> 射程**只沿平分线方向**沿射线求交，不用点距离、不做多束可行性判断（旧版的"双束命中 + 门前不相交"
> 判据已随共享平转机构一起移除）。射程是否在 `[minRange, maxRange]` 内由 `sol.rangeValid` 单独表达，
> 超出区间的一侧只预载、不发射（§5.1）。

### 3.4 无有效定位

`pose` 或 `goal` 非有限时（每个实例各自判定）：

- `autoSolution = null`、`autoYawFeasible = false`、`autoInNoShootArea = false`、`gate.clear()`；
- 平转保持 `yawController.getTargetYaw()`；
- 本侧发射器 `speed = 0`、`pitch = getMaxPitch()`、扳机关闭（安全姿态）；
- 返回 `false`。

### 3.5 三个连续模型（每个发射器各自一套，共 6 个）

`Shooter.solveAtRange(yaw, range)` 统一套用：

1. **仰角模型 M1（大球）/ M4（小球）——余切线性回归**

$$
\cot\alpha = a\cdot\hat R + b,\qquad \alpha=\operatorname{atan2}(1,\ \cot\alpha)
$$

$\hat R=\min(\max(R,R_{min}),R_{max})$，不外推；$\alpha$ 单位 rad。

2. **俯仰插值 M3 / M6——位置 ↔ 物理仰角**

标定点 `pitchPosPoints`（升序）与 `pitchDegPoints`（实测 deg）一一对应、至少 2 点；
按 $\alpha$ 分段线性插值得舵机位置，再按 `pitchQuantStep` 量化（默认 0.005）。
超出表端点时取端点位置，不外推。

3. **转速模型 M2 / M5——射程平方 → 转速平方的线性回归**

$$
s^{2}=k\cdot\hat R^{\,2}+n,\qquad
s=\operatorname{round}\!\left(\sqrt{\max(0,\ s^{2})}\right)
$$

$s^{2}\le 0$、NaN 或溢出（含系数未标定为 0）时取 $s=0$；再按 `speedMax` 钳制到 `[0, speedMax]`。

4. **射程有效性**：`rangeValid = range ∈ [minRange, maxRange]`；区间外速度/仰角仍取端点值，
   但该侧不自动发射，只按预载规则保持姿态。
5. **模型非法兜底**：`pitchCot` / `speedModel` / `pitchInterp` 任一 `isValid()==false` 时，
   返回 `pitch = pitchMax, speed = 0, rangeValid = false`（不会自动发射）。

当前标定表（`Shooter` 静态块，实机实测）：

| 发射器 | pos（升序） | 物理仰角 deg |
|---|---|---|
| 大球 M3 | 0.07, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9 | 53.55, 53.05, 51.10, 48.75, 45.25, 41.50, 38.15, 34.85, 32.45, 31.25 |
| 小球 M6 | 0, 0.1, 0.2, 0.3, 0.4, 0.5 | 61.5, 59.8, 57.5, 53.8, 50.4, 47.65 |

> 两张表都是“pos 越大，物理仰角越小”。
>
> **六个模型均已标定**：
>
> - 大球：`cot α = 0.010089·R + 0.059100`，`s² = 128.299·R² + 2120782`；
> - 小球：`cot α = 0.008664·R + 0.219052`，`s² = 198.1856·R² + 1485849`。
>
> 有效射程区间：大球 `[15, 65] in`、小球 `[32, 63] in`；区间外取端点、不外推。

---

## 4. 平转执行（`YawController`）：舵机位置直写 + 绝对编码器判到位

每侧一个 `YawController` 实例（`Turret` 的 `public final` 字段）：
舵机 `yawBig` / `yawSmall`（`Servo`）＋ 绝对模拟编码器 `encoderBig` / `encoderSmall`（`AnalogInput`，
经 `Processors/Sensors/AnalogEncoder` 包装，内置 EMA、输出 `[0, 2π)`）。

**没有 PID、没有前馈、没有 SlotConfig、没有 tick 换算、没有折返抑制、没有角速度判据。**
舵机内部完成位置保持，编码器只用来判定"是否到位"。

### 4.1 换算

目标 → 舵机位置（每帧直写）：

$$
pos=\operatorname{clamp}\left(pos_{zero}+\frac{\text{yaw}_{target}}{radPerPos},\; pos_{min},\; pos_{max}\right)
$$

编码器 → 实测角：

$$
\text{yaw}_{meas}=\operatorname{wrap}\left(dir\cdot\frac{ang_{enc}-ang_{zero}}{radPerYaw}\right),
\qquad ang_{enc}=\texttt{AnalogEncoder.getAngle()}
$$

到位误差（自然处理 ±π 环绕）：

$$
error=\operatorname{wrap}\bigl(\text{yaw}_{target}-\text{yaw}_{meas}\bigr)
$$

`radPerPos` / `radPerYaw` 为 0 或非有限时按 1.0 保护（避免除零）。

### 4.2 每帧 `update(targetRad)` 的固定顺序

1. **非有限目标** → `stop()` 并返回 false（不下发动作）；
2. **钳制**：`target ∈ [−getYawRange(), +getYawRange()]`（本侧范围，饱和钳制，不做 2π 折返）；
3. **目标死区**：与已下发目标差 ≤ `targetDeadbandRad` 时保持旧目标（首帧必定下发一次）；
4. **每帧写一次舵机**：`servo.setPosition(pos)`，重复写同一位置不产生动作；
5. **每帧唯一一次硬件采样**：`measuredYaw = toYaw(encoder.update())`，随后算 `error`；
6. **到位判据**：`|error| ≤ onTargetToleranceRad` 时计数加一（封顶 `onTargetFrames`），否则清零；
   连续 `onTargetFrames` 帧满足才返回 true。

`stop()` 只清 `onTargetCount / onTarget / error / targetValid`，**不向舵机写位置**（舵机保持最后指令）。
需要回正时先 `update(0)` 或 `Turret.updateStow()` 再 `stop()`。

`getMeasuredYaw()` 是"立即采样"的刻意例外，仅供手动模式首帧初始化使用。

### 4.3 参数（`YawController`，`@Config` 静态字段，Dashboard 实时可调）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `bigServoZeroPos` / `smallServoZeroPos` | 0.5 / 0.5 | yaw = 0 时的舵机位置（**占位值**） |
| `bigServoRadPerPos` / `smallServoRadPerPos` | π / π | 每 1.0 舵机位置对应的炮台转角 (rad，含方向符号)（**占位值**） |
| `bigServoMinPos` / `bigServoMaxPos` | 0 / 1 | 大炮台舵机允许位置区间（机械限位保护） |
| `smallServoMinPos` / `smallServoMaxPos` | 0 / 1 | 小炮台舵机允许位置区间 |
| `bigEncoderZeroRad` / `smallEncoderZeroRad` | 0 / 0 | yaw = 0 时的编码器角度 (rad，`[0, 2π)`)（**占位值**） |
| `bigEncoderRadPerYaw` / `smallEncoderRadPerYaw` | 1 / 1 | 传动比：编码器转角 / 炮台转角；约束 `|ratio · bigYawRange| ≤ π`（小球侧用 `smallYawRange`）（**占位值**） |
| `bigEncoderDir` / `smallEncoderDir` | 1 / 1 | 编码器方向（±1） |
| `bigEncVoltMin` / `bigEncVoltMax` | 0.014 / 3.239 | 大炮台编码器标定电压（白：min/max）；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `smallEncVoltMin` / `smallEncVoltMax` | 0.013 / 3.236 | 小炮台编码器标定电压（蓝：min/max）；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `encoderAlpha` | 0.8 | `AnalogEncoder` 内置角度 EMA 系数；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `bigYawRange` | π/2 | 大球侧平转目标钳制范围 (rad，取绝对值)，即本侧 ±90° 机械硬限位；目标超出本侧范围时 `autoYawFeasible=false`，不发射 |
| `smallYawRange` | π/2 | 小球侧平转目标钳制范围 (rad，取绝对值)，即本侧 ±90° 机械硬限位；目标超出本侧范围时 `autoYawFeasible=false`，不发射 |
| `targetDeadbandRad` | 0.005 | 目标死区 (rad)，抑制位姿噪声引起的舵机高频微动 |
| `onTargetToleranceRad` | 0.03 | 到位容差 (rad，≈1.7°) |
| `onTargetFrames` | 3 | 到位消抖帧数 |

> 所有零位 / 传动比 / 方向都是**占位默认值，必须用 `TurretPanCalibration` 实测回填**（§7）。

### 4.4 遥测键（每侧一套，前缀 `Big ` / `Small `）

`Yaw target (deg)`、`Yaw current (deg)`、`Yaw error (deg)`、`Yaw on target`、
`Yaw servo pos`、`Yaw encoder (deg)`。两个实例同帧输出互不覆盖（前缀不同）。

---

## 5. 目标分配、就绪与扳机

### 5.1 每发射器目标分配（`resolveTarget`，顺序不可调）

分支只依赖**本侧**状态（`autoYawFeasible` 是本侧解算的可行性，不含对侧信息）：

1. **强制释放**（`forceRelease=true`，且上层已按 `AimMode` 与扳机抑制折算）→ 直接用解算
   `{sol.speed, sol.pitch}`，扳机强制开；
2. **平转不可行**（`autoYawFeasible=false`）→ 保持上一帧 `getTargetSpeed() / getTargetPitch()`，
   本帧不自动释放扳机；
3. **允许发射且射程有效**（`allowFire=true && sol.rangeValid`）→ 用解算
   `{speed, pitch}`，其中转速附加 `HypParams.autoFireSpeedTrim`（钳到 ±150 tick/s，仅此路径生效）；
   射程超出 `[minRange, maxRange]` 的一侧**只预载、不发射**；
4. **预载**（`preloadFor`，**开关只控制飞轮转速，俯仰始终按解算结果预载**）：
   - 近端（`sol.range < minRange` 或**车辆中心**在 `NoShootArea` 内）→
     `pitch` 取 `minRange` 处解算值，`speed = preload ? min(near.speed, preSpeedMax) : 0`；
   - 远端（`sol.range > maxRange`）→ `pitch` 取 `maxRange` 处解算值，
     `speed = preload ? preSpeedMax : 0`；
   - 区间内 → `pitch = sol.pitch`；`speed = preload ? min(sol.speed, preSpeedMax) : 0`。

注意 `NoShootArea` 判据用 `pose.position`（车辆中心），不是炮台旋转中心。

`updateAutoAssist()` 是特殊组合：`allowFire=true`（机构按发射解算值，不按 `preSpeedMax` 钳制）
+ `preload=true` + `triggerInhibit=true`（扳机恒关），供手动模式按住 GP2.Y 复制自动参数。

### 5.2 机构就绪（`Shooter.isReady`）

- 飞轮：`targetSpeed > 0` 且 `FlywheelCalculator.isSettled()`（误差在 `settleFrac` 带内、
  连续 `settleFrames` 帧）；
- 俯仰：目标变更后经过 `pitchSettleTime`（0.25 s，舵机无位置反馈，用时间近似）；
- 转速死区：新目标与当前目标差 < `speedDeadband` 时不刷新目标（避免逐帧清零稳态计数）。

### 5.3 自动扳机（`TriggerGate`）

每侧一个独立状态机，实际签名为：

```java
update(boolean forceRelease, boolean allowFire, boolean yawFeasible,
       boolean canFire, boolean yawHoldOk, double nowSec, double holdSec)
```

其中 `Turret` 传入的实参为

```text
forceRelease = 扳机未抑制 && forceRelease
allowFire    = 扳机未抑制 && allowFire
yawFeasible  = autoYawFeasible
canFire      = autoYawFeasible && yawReady && mechReady && sol.rangeValid
yawHoldOk    = (autoYawFeasible && yawReady) && sol.rangeValid
nowSec       = seconds()
holdSec      = fireHoldTimeOverride > 0 ? fireHoldTimeOverride : fireHoldTime
```

判定顺序：

1. 强制释放 → 开，清保持窗口；
2. 不允许发射或平转不可行 → 关，清保持窗口；
3. `canFire` → 开，并把保持窗口推到 `nowSec + holdSec`；
4. 否则 → 仅在 `yawHoldOk && nowSec < holdUntil` 时继续开（保持窗口内续开），否则关。

任何 `true → false` 下降沿（`justReleased()`）→ `resetBallCount()` 清空球道计数。
**保持窗口只吸收“转速/俯仰就绪”的逐帧抖动，不吸收指向失效。**

`isFiring()` 返回 `gate.isFired()`，是上层送球联动与遥测的唯一真值来源。
`setFireHoldTimeOverride(seconds)` 临时改写保持时长（`<= 0` 恢复全局 `fireHoldTime`），
自动 Action 用它把一次扳机拉长到 1.5 s 级别。

### 5.4 遥测分段（`Turret.setTelemetry`）

`aimSource == AUTO` 时输出 `-- Big/Small turret auto aim --` 分节，键：
`Big AutoYaw target (deg)`、`Big AutoYaw feasible`、`Big AutoYaw on target`（取自
`yawController.isOnTarget()`）、`Big Auto chassis aim`、`Big Auto preload`、
`Big Auto in no-shoot area`、`Big Auto fired`（`gate.isFired()`），以及解算存在时的
`Big Auto range (in)`、`Big Auto pitch`、`Big Auto speed (tick/s)`。

`aimSource == MANUAL`（`updateManual` 路径）时输出 `-- Big/Small turret manual aim --` 分节，键：
`Big Manual yaw mode`、`Big Manual angle (deg)`、`Big Manual yaw target (deg)`。

`update` / `updateStow` 路径下 `aimSource = NONE`，只有 `YawController` 与 `Shooter` 的基础键。
两个实例只输出各自前缀的键，同帧互不覆盖；分节内没有"两侧合并"的汇总键。

上层 `TeleOpMainBase` 另有 `Aim source`（`AUTO` / `MANUAL`）、`Auto fire side`（`AimMode`）、
`Auto allow fire big / small`（两侧折算后的 `allowFire`）、`Fire ready big/small`（`update` 返回值）。

---

## 6. 需要标定的全部参数

### 6.1 场地球门与几何（`HypParams` / `Turret`）

| 参数 | 当前值 | 说明 |
|---|---|---|
| `Red/BlueAudienceUp/Down` | (±19.5, ±12.75) | 球门中心点；换场地/换赛季必须重测 |
| `GoalHalfWidthIn` | 10.0 | 球门半宽（开口宽 20 in） |
| `Turret.RelPosBig` | (−2.362, −4.173) | 大球旋转中心车体坐标；用卷尺/图纸测 |
| `Turret.RelPosSmall` | (−2.362, 4.567) | 小球旋转中心车体坐标 |
| `Turret.FIELD_CENTER` | (0, 0) | 平分线 180° 退化时用于选半侧；与场地原点一致 |
| `HypParams.NoShootArea` | 矩形 x∈[−24,24]、y∈[−72,72] | 不可发射区凸多边形；设 null 关闭 |
| `HypParams.autoFireSpeedTrim` | 0.0 (tick/s) | 自动发射转速微调，钳到 ±150 |
| `Turret.fireHoldTime` | 0.15 s | 自动发射最短保持；按舵机动作时间调 |

### 6.2 平转（`YawController`）

参数含义与默认值见 §4.3。**零位、传动比、方向三类全部是占位值，必须用
`TurretPanCalibration` 实测回填**：

| 参数 | 默认（占位） | 标定方法 |
|---|---|---|
| `bigServoZeroPos` / `smallServoZeroPos` | 0.5 | 让炮口朝车头（yaw = 0），读当前舵机位置 |
| `bigEncoderZeroRad` / `smallEncoderZeroRad` | 0 | 在上述零位读编码器角度 |
| `bigServoRadPerPos` / `smallServoRadPerPos` | π | 给已知位置增量 Δpos，量出实际转角 Δyaw → `Δyaw/Δpos`（带符号） |
| `bigEncoderRadPerYaw` / `smallEncoderRadPerYaw` | 1 | 同上增量下读 Δenc → `Δenc/Δyaw`；须满足 `|ratio·bigYawRange| ≤ π`（小球侧用 `smallYawRange`） |
| `bigEncoderDir` / `smallEncoderDir` | 1 | 保证"炮台逆时针 → measuredYaw 增大"；符号不对取 −1 |
| `bigServoMinPos/MaxPos`、`smallServoMinPos/MaxPos` | 0 / 1 | 设成机械安全区间（左右留余量） |
| `bigEncVoltMin/Max`、`smallEncVoltMin/Max` | 0.014/3.239、0.013/3.236 | 编码器全行程实测电压端点；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `bigYawRange` | π/2 | 大球侧机械硬限位（rad，取绝对值）；目标超出本侧范围时 `autoYawFeasible=false`，不发射；改动后必须复核传动比约束 |
| `smallYawRange` | π/2 | 小球侧机械硬限位（rad，取绝对值）；目标超出本侧范围时 `autoYawFeasible=false`，不发射；改动后必须复核传动比约束 |
| `targetDeadbandRad` | 0.005 | 手感调：静止时舵机不应有高频微动 |
| `onTargetToleranceRad` / `onTargetFrames` | 0.03 / 3 | 到位判据；过松会带偏发射，过紧会永不释放扳机 |
| `encoderAlpha` | 0.8 | 编码器 EMA；噪声大调小；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |

### 6.3 俯仰插值 M3 / M6（`PitchInterpModel`）

| 参数 | 说明 |
|---|---|
| `pitchPosPoints` | 俯仰舵机位置（0~1，严格升序） |
| `pitchDegPoints` | 对应实测物理仰角（deg） |
| `Shooter.Params.pitchMin / pitchMax` | 机械行程；大球 0~1，小球 0~0.5 |
| `Shooter.Params.pitchQuantStep` | 解算量化步长，默认 0.005 |
| `Shooter.Params.pitchSettleTime` | 仰角到位近似时间，默认 0.25 s |

标定方法：`PitchInterpCalibration` OpMode 逐点记录后粘贴数组。

### 6.4 仰角模型 M1 / M4（`PitchCotModel`）

| 参数 | 说明 |
|---|---|
| `cotSlope` a | `cot α = a·R + b` 斜率 (1/in) |
| `cotIntercept` b | 截距（无量纲） |
| `minRange / maxRange` | 有效射程：大球 15~65 in、小球 32~63 in；区间外取端点，不外推 |

采集：`AimModelCalibrationTuner` 打点记录 CSV，程序外拟合（Excel/Python）后填回。

### 6.5 转速模型 M2 / M5（`SpeedModel`）

| 参数 | 说明 |
|---|---|
| `speedSlope` k | `speed² = k·R² + n`，单位 (tick/s)²/in² |
| `speedIntercept` n | 截距 (tick/s)² |
| `minRange / maxRange` | 与仰角模型同区间（大球 15~65、小球 32~63 in） |
| 解算 | `speed = sqrt(max(0, k·R² + n))`；结果 ≤0 / 非有限时取 0 |

### 6.6 飞轮闭环（`FlywheelParams.BIG / SMALL`）

| 参数 | 当前值（BIG / SMALL） | 说明 |
|---|---|---|
| `kS` | 0.02945 / 0.02945 | 静态摩擦前馈 |
| `kff` | 3.8307e-4 / 3.8346e-4 | 速度前馈（duty/(tick/s)） |
| `kp` | 1.9095e-3 / 1.739e-3 | 速度环 P |
| `ki` | 2.59224e-3 / 2.50771e-3 | 速度环 I |
| `maxI` | 0.3 / 0.3 | 积分限幅 |
| `dutyMin / dutyMax` | 0 / 1 | 输出限幅 |
| `quantStep` | 20 / 20 | 编码器测速量化台阶 (tick/s) |
| `settleFrac / settleFrames` | 0.02 / 10 | 稳态判据 |
| `tauVMax / tauVMin` | 0.055 / 0.012 s | 速度滤波时间常数调度 |
| `eLoFrac / eHiFrac` | 0.50 / 1.50 | 速度滤波拐点 |
| `iFreezeTimeoutSec` | 1.5 / 1.5 | 积分冻结兜底 |
| `useVoltageNorm / vBusNominal` | true / 12.0 V | 母线电压归一化 |
| `vScaleMin / vScaleMax` | 0.85 / 1.25 | 电压比例限幅 |
| `tauBus / tauBusFast / busHandoffSec` | 1.0 / 0.08 / 0 | 母线慢/快滤波与切换 |
| 飞轮方向位（`FlywheelParams`，装配相关） | true / true | 飞轮转向；接线/装配反了必须改 |
| `speedMax` | 2000 / 2000 tick/s | 最大转速 |

### 6.7 预载与扳机（`Shooter.Params`）

| 参数 | 当前值 | 说明 |
|---|---|---|
| `preSpeedMax` | 大球 1700 / 小球 1850 tick/s | 预载最大转速（按发射器分开） |
| `Shooter.ShotSolution.rangeValid` | 自动计算 | 射程是否在 `[minRange, maxRange]` 内；无效侧只预载、不发射 |
| `speedDeadband` | 20 tick/s | 转速目标死区 |
| `triggerOnPos / triggerOffPos` | 大球 0.4 / 0.65；小球 0.3 / 0.55 | 扳机释放/关闭舵机位置 |
| `pitchMin / pitchMax` | 0 / 1；小球 0 / 0.5 | 俯仰机械行程 |

---

## 7. 标定顺序（推荐）

1. **平转静态参数**（[TurretPanCalibration.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/TurretPanCalibration.java)）
   ——依次完成三段：
   1. **零位**：小幅摆舵机找炮口朝车头（yaw = 0）的位置 → 填 `big/smallServoZeroPos`；
      读该处编码器角度 → 填 `big/smallEncoderZeroRad`；
   2. **传动比与方向**：给一侧舵机已知位置增量（如 0.25），量出实际转角 Δyaw →
      填 `big/smallServoRadPerPos = Δyaw/Δpos`；同时读编码器变化 Δenc →
      填 `big/smallEncoderRadPerYaw = Δenc/Δyaw`，方向不对改 `big/smallEncoderDir`；
   3. **限位**：把 `big/smallServoMinPos / MaxPos` 设成机械安全区间；
   校验：在覆盖行程的两三个位置比较遥测的 `Big yaw expected (deg)` 与 `Big yaw measured (deg)`，
   偏差应小于 `onTargetToleranceRad`（默认 0.03 rad ≈ 1.7°）；偏差随位置线性增大说明传动比未标好。
2. **俯仰表 M3 / M6**：用 `PitchInterpCalibration` 逐点记录“舵机位置 → 实测仰角”；
3. **采样本**：`AimModelCalibrationTuner` 在不同射程/仰角/转速下打点，导出 CSV；
4. **回归**：程序外拟合 `cot α = a·R + b` 与 `speed² = k·R² + n`（自变量取 `R²`、因变量取 `speed²`），分别填 6.4 / 6.5；
5. **验证**：现场开“自动参数”对比解算与实际弹道，必要时调 `preSpeedMax`、
   `pitchQuantStep`、`speedDeadband`、`fireHoldTime`。

> 标定完成后两台舵机各自独立标定，**不要**假设两侧参数相同（零位、方向、限位都可能镜像）。

---

## 8. 注意事项

- **单位**：模型内部仰角为 rad；插值表输入/输出为 deg；下发舵机为位置 [0,1]。
  换算链：`α(rad) → α(deg) → posForAlphaDeg → pos`，不要混用。
- **两侧平转完全独立**：没有共享电机、没有内收差角、没有"共同瞄准模式"的几何约束；
  两侧解算只共享 `pose` / `goal`，其余（`relPos`、`yawController`、`shooter`、`TriggerGate`）各自独立。
- **`AimMode` 只控制允许发射侧**：它不参与任何平转目标计算；被屏蔽侧仍按自己的平分线瞄准与预载。
- **`updateStow()` 必须每帧调用**：舵机靠位置指令保持，停止更新就会停在最后指令处。
- **射程区间外只预载**：`clampRange` 取端点、不外推；超出大球 `[15, 65]`、小球 `[32, 63]` 的一侧
  不会自动发射（`rangeValid=false`），只按第 5.1 节的近端/远端规则预载。
  强制释放仍可越过该限制（但仍受 `AimMode` 的允许发射侧约束）。
- **`getMaxPitch()/getMinPitch()` 是舵机位置极值**，不是物理最高/最低仰角；
  当前表为“pos 大 → 仰角小”，使用安全姿态时需按实际表方向理解。
- **平分线退化是罕见的**：只有炮台几乎落在球门线段所在直线上时才走 180° 分支；
  一旦走该分支，目标是球门线段的法向（指向场地中心半侧），不是"保持上一帧"——
  保持上一帧只发生在返回 NaN（输入非法）的场合。
- **平转不可行/模型非法**：保持上一目标或 `speed=0`，不会自动扣扳机。

## 9. 数据记录
small:
- range=34.5 in, speed=1320, pos=0.1,pitch=59.8, cot=0.582, s2=1742400, r2=1192.6
- range=47.7in, speed=1450, pos=0.3, pitch=53.8deg cot=0.732, s2=2102500, range2=2273.7
  
big:
- pos=0.440 pitch=62.0deg cot=0.531 vTgt=1540 ranae=44.9in vTat2=2371600 range2=2011.9
- pos=0.400 pitch=63.6deg cot=0.496 vTgt=1520 vAct=1520 range=36.6in Tgt2=2310400 vAct2=2310400 range2=1336.6
- pos=0.430 pitch=62.4deg cot=0.522 vTgt=1500vAct=1500 range=37.0in Tgt2=2250000 vAct2=2250000 range2=1371.3
- pos=0.100 pitch=72.8deg cot=0.310 vTgt=1420 vAct=1420range=17.8in vTat2=2016400 vAct2=2016400 range2=318.5
-  pos=0.900 pitch=49.5deg cot=0.854 vTgt=1620 vAct=1620range=63.8in vTgt2=2624400 vAct2=2624400 range2=4065.5
