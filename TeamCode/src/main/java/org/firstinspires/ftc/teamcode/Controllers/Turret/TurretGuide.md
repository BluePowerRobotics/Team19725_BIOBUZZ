# 炮台（Turret）瞄准与发射指南

本文说明 `Controllers/Turret` 下炮台的**自动瞄准**、**手动瞄准**、**发射门控**的计算逻辑，以及**自动标定流程**与**比赛操作方法**。所有结论均来自当前代码实现，若代码改动请同步更新本文。

---

## 1. 结构与职责划分

| 部件 | 文件 | 职责 |
| --- | --- | --- |
| `Turret` | [Turret.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java) | **单炮台**控制器：1 个 `YawController` + 1 个 `Shooter`，按侧独立解算/预载/判到位/扣扳机 |
| `YawController` | [YawController.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/YawController.java) | 平转执行器：**舵机位置直写 + 绝对编码器判到位** |
| `Shooter` | [Shooter.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Shooter.java) | 单发射器：飞轮速度环、俯仰舵机、扳机舵机；以及射程→转速/仰角解算 |
| `TriggerGate` | [TriggerGate.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/TriggerGate.java) | 单侧自动扳机状态机（含最短释放保持窗口） |
| `AimGeometry` | [AimGeometry.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java) | 纯几何：炮台地面位置、角平分线方位、沿射线到球门面的距离 |
| `FlywheelParams` / `FlywheelCalculator` | `utility/Shooter/` | 飞轮速度环参数与计算、稳态判据 |
| `RobotPosition` | `Processors/RobotPosition/` | 提供车辆位姿 `Pose2d` 与当前球门 `getGoalPose()` |
| `TurretPanCalibration` | [TurretPanCalibration.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/TurretPanCalibration.java) | 平转标定台：直接驱动两个平转舵机并读回两个绝对编码器 |

机械结构：**一个大球发射器 + 一个小球发射器**，各自有**独立的平转舵机**与**独立的绝对编码器**，两侧平转互不依赖（不再共用平转电机）。每个发射器各有一个飞轮、一个俯仰舵机、一个扳机舵机。

因此 `Turret` 是**单炮台类**，每台机器人持有**两个实例**：

```java
turretBig   = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
turretBig.stop();
turretSmall.stop();
```

实例内部（均为 `public final`）：`YawController yawController`、`Shooter shooter`（另有 `getShooter()`）。`getName()` 返回 `"Big"` / `"Small"`，用作遥测前缀；`getSide()` 返回 `Turret.Side`。

器件名（HardwareMap 配置必须一致）：

- 平转舵机：`yawBig` / `yawSmall`
- 平转绝对编码器（Analog Input）：`encoderBig` / `encoderSmall`
- 大球：`shooterBig` / `pitchBig` / `triggerBig`
- 小球：`shooterSmall` / `pitchSmall` / `triggerSmall`

`Turret` 的主要入口重载：

| 方法 | 用途 |
| --- | --- |
| `update(yaw, pitch, speed, trigger)` | **直接目标**（手动直驱 / 测试 / 收纳）：按侧直接下发平转、俯仰、转速与扳机 |
| `updateStow()` | 收纳姿态 = `update(0, shooter.getParams().pitchMax, 0, false)`；**必须每帧调用**（舵机靠位置指令保持） |
| `update(allowFire, preload, forceRelease)` | **自动瞄准**，位姿/球门由 `RobotPosition` 提供 |
| `updateAutoAssist()` | 手动瞄准按住 Y 时的**参数辅助**：按自动解算驱动机构，扳机恒关，转速取发射解算值 |
| `updateManual(yawRate, pitch, speed, trigger)` | **手动瞄准**：摇杆给角速度并**速率积分**，俯仰/转速/扳机由操作手给 |

状态与配置：

| 方法 | 说明 |
| --- | --- |
| `boolean isAutoAimReady()` | 最近一次自动解算是否可用（平转在限位内且解算存在） |
| `boolean isFiring()` | 本侧扳机是否实际处于释放状态（含保持窗口与强制释放） |
| `setFireHoldTimeOverride(double)` | 临时指定扳机保持时长（`≤ 0` 恢复全局 `fireHoldTime`） |
| `setChassisAimMode(boolean)` / `isChassisAimMode()` | 底盘瞄准模式：开启后本侧平转目标恒为 0，且射程沿车头方向（`pose.heading`）计算 |
| `YawMode { RELATIVE, ABSOLUTE, GOAL }` / `getManualYawMode()` / `setManualYawMode()` / `cycleManualYawMode()` / `getManualAngle()` | 手动平转三模式与状态 |
| `stop()` | 平转停输出（不写舵机）、发射器停转、关扳机、清自动/手动状态 |
| `setTelemetry()` | 输出遥测（调用方自行 `telemetry.update()`） |

静态量：`RelPosBig = (-2.362, -4.173)`、`RelPosSmall = (-2.362, 4.567)`（相对坐标，英寸）、`fireHoldTime = 0.15`（两个实例可各自 override）、`FIELD_CENTER = (0, 0)`（平分线退化时选择半侧的参考点，私有）。

---

## 2. 坐标系与符号约定

全部沿用 RoadRunner / `FTC_Format.md` 的约定：

- 场地坐标系：原点在场地某固定点，`x`、`y` 为英寸，`heading`（记作 θ）为**车头朝向**，逆时针为正。
- 车体相对坐标系：`x` 指向**车头**，`y` 指向**车体左侧**。
- 平转角 `yaw`：`yaw = 0` 表示该侧发射器朝向车头方向，**逆时针为正**。两侧各自有独立的 `yaw`，互不约束。
- 平转机械行程：`yaw ∈ [-bigYawRange, +bigYawRange]`（小球侧为 `smallYawRange`），两侧默认均为 π/2（即 **±90°**），两侧行程可独立配置；运行期按侧取值用 `yawController.getYawRange()`（取绝对值）。任一朝向在该区间内的表示是唯一的，所以代码中**不叠加 2π 分支**。
- 角度归一化：`Vector2D.normalizeAngle(a)` 把角度折算到 `(-π, π]`；到位误差用 `normalize(target − measured)` 计算，±π 环绕由此自然消去。

因为硬限位在 ±90°，超出部分会被**饱和钳制**（而不是折到另一侧）；`+90°` 与 `−90°` 是相反朝向而非同一朝向，因此不存在"跨缝表示歧义"，也不需要任何折返抑制逻辑（见 §7.3）。

---

## 3. 自动瞄准解算

入口：每个实例的 [Turret.update(allowFire, preload, forceRelease)](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)，每帧对 `turretBig`、`turretSmall` 各调用一次。

> **球门来源**：`Turret` 自己不选门，每帧读 `RobotPosition.getGoalPose()`。该缓存由 `RobotPosition.update()` 按以下优先级刷新：
>
> 1. **本帧 MT1 非 MIDDLE 观测**（`AUDIENCE_UP` / `AUDIENCE_DOWN`）优先级最高，直接决定球门；
> 2. 否则保持上一帧选择（最近一次非 MIDDLE 读数，或 TeleOp 中操作手手动设置：GP2.LT/RT）；
> 3. 从未观测到抬升侧、操作手也未设置时默认 Up。
>
> - `AUDIENCE_UP` → 本颜色的 `*AudienceUp`；`AUDIENCE_DOWN` → `*AudienceDown`（抬升侧 = 打同侧）。
> - 操作手手动入口：`RobotPosition.setManualGoalDown(boolean)`（TeleOp 按键映射见 §10）。
>
> ⚠️ 自动阶段底盘用的 `AutoAimAction` / `AutoTurretAimShootWithChassisAction`（两套程序族各一份）内部仍按「抬升侧 = 同侧、`MIDDLE` 保持上次锁定」选择球门，与 `RobotPosition` 结论一致。**自动阶段不再有"全局瞄准模式"**：两个 Action 直接对**大球**传 `allowFire = false`（只预载、不发射）、对**小球**传 `allowFire = 触发使能`。也就是说自动阶段的发射侧别由调用方显式指定，而不是靠修改某个全局模式。详见 §3.0 与 [AimCalc.md](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/AimCalc.md)。
>
> ⚠️ TeleOp 中 GP1.LT/RT 的车头瞄准**不读** `RobotPosition.getGoalPose()`：它按扳机与颜色直接选择车头球门（见 §10），只影响车头朝向，不改写炮台/共享球门。因此按住 GP1 扳机时车头与炮口可能暂时指向不同球门，这是有意保留的操作便利。

### 3.0 两侧独立平分线 + `AimMode` 只决定"哪一侧允许发射"

**每个炮台各自对准"本炮台位置 → 球门两端点"的角平分线**，与大球/小球之间没有共同的平转目标，也就不存在内收差角、双束几何可行性之类的耦合判据。

`TeleOpMainBase.AimMode { BIG, SMALL, BOTH }`（默认 `BOTH`）**只决定哪一侧允许发射**：

```java
boolean allowedBig   = aimMode != AimMode.SMALL;
boolean allowedSmall = aimMode != AimMode.BIG;
turretBig.update(fireKey && allowedBig, preloadEnabled, forceRelease && allowedBig);
turretSmall.update(fireKey && allowedSmall, preloadEnabled, forceRelease && allowedSmall);
```

- **双人模式**：自动瞄准下用 **GP2 十字键** 设定 —— ← = `SMALL`、→ = `BIG`、↑ = `BOTH`（边沿触发，见 §10.2）。
- 每局重置为 `BOTH`。
- 未被选中侧**照样瞄准、照样预载**（仍按自己的平分线解算），只是 `allowFire = false`、扳机不会释放。

| 模式 | 允许发射 | 平转目标 |
| --- | --- | --- |
| `BIG` | 仅大球 | 两侧各按自己的平分线（互不依赖） |
| `SMALL` | 仅小球 | 同上 |
| `BOTH` | 两侧（几何各自可行时） | 同上 |

> 旧的"共享平转角 + 固定内收差角 + 双束可行性判定"是针对**单电机**结构的补偿；改为双舵机后已全部删除。`AimGeometry.dualBeamFeasible` 等双束判据保留在工具类里但**已不再被瞄准路径调用**（仅历史参考）。

### 3.1 发射器实际位置

发射器旋转中心在车体上的投影由 `RelPosBig` / `RelPosSmall` 给出（车体相对坐标，英寸），见 [Turret.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)：

```java
public static Vector2D RelPosBig = new Vector2D(-2.362, -4.173);   // 实机标定值
public static Vector2D RelPosSmall = new Vector2D(-2.362, 4.567); // 实机标定值
```

旋转到场地系（逆时针旋转 θ）：

$$
p_s = p + R(\theta)\, r,\qquad
R(\theta)=\begin{bmatrix}\cos\theta & -\sin\theta\\ \sin\theta & \cos\theta\end{bmatrix}
$$

即 [AimGeometry.shooterGroundPos](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java) 中（自动瞄准与手动 `GOAL` 模式都调用它）：

```java
Vector2D rotated = Vector2D.rotate(relPos != null ? relPos : Vector2D.ZERO,
        pose.heading.toDouble());
return new Vector2D(pose.position.x + rotated.getX(),
        pose.position.y + rotated.getY());
```

`RelPos` 是**车体坐标系下的固定偏移**（发射器相对机器人几何中心的安装位置），不是随 yaw 变化的量——发射器绕自己的平转轴旋转，但旋转中心本身在车体上不动。

### 3.2 所需平转角（角平分线）

每个炮台单独计算，输入是本炮台的地面投影 `C_s`、球门前沿中点 `g`、半宽 `H = HypParams.GoalHalfWidthIn = 10 in`：

$$
E_\pm = (g_x,\ g_y \pm H),\qquad
u_\pm = \frac{E_\pm - C_s}{\lVert E_\pm - C_s \rVert},\qquad
w = u_+ + u_-
$$

$$
\beta =
\begin{cases}
\operatorname{atan2}(w_y,\ w_x), & \lVert w \rVert > 10^{-4}\\
\text{退化分支}, & \text{否则}
\end{cases}
\qquad
yaw = \operatorname{wrap}(\beta - \theta)
$$

**退化分支（两端点方向恰好相反，约 180°）**：两端点相对炮台几乎共线时和向量趋零，`atan2(0,0)` 会返回 0（把平分线错当车头方向）。此时取球门线段的法向 `n = (+1, 0)`（球门开口沿 y 轴，`rot90(seg) = (−seg.y, seg.x)`），并用 `dot(n, FIELD_CENTER − C_s) < 0` 把它翻向场地中心所在半侧；恰好为 0 时保留 `+n` 作为确定性兜底。

实现见 [AimGeometry.bisectorToGoalYaw](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java)，输入含非有限值时返回 `NaN`（上层据此进入"保持上一帧 + 不发射"通路）。

### 3.3 射程

每个炮台沿**自己**的射线（场地朝向 `θ + yaw`）与球门前沿直线 `x = g_x` 求交：

$$
d = \frac{g_x - C_{s,x}}{\cos(\theta + yaw)},\qquad \cos(\theta+yaw) \ne 0,\ d > 0
$$

实现 [AimGeometry.rangeAlongRayToX](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/AimGeometry.java)。例：炮台方向与球门前沿（y 轴）夹角 30°、垂直距离 20 in，则 `d = 20 / cos 60° = 40 in`。

- 射线背向球门面或几乎平行（`|cos| ≤ 1e-6`、`d ≤ 0`）时返回 `NaN`，视为**平转不可行**：保持上一帧目标与解算、不自动发射，**不**退化为点到点距离。
- 射程作为 M1/M4 仰角回归与 M2/M5 转速线性模型的输入（解算前先钳到该侧标定区间，§3.4/§3.5）。
- BIG / SMALL / BOTH 三分支已删除：两侧走的是**同一条单侧公式**，只由各自的炮台位置决定。

### 3.4 连续瞄准模型（大球 M1~M3 / 小球 M4~M6）

仰角是连续量。每颗球持有 **3 个独立模型**，大球与小球的参数、标定表完全分开：

| 编号 | 模型 | 公式 | 实现 |
| --- | --- | --- | --- |
| M1 / M4 | 射程 → 仰角（余切线性回归） | `cot α = cotSlope·R + cotIntercept`，`α = atan2(1, cot α)` | `Params.pitchCot`（`PitchCotModel`） |
| M2 / M5 | 射程平方 → 转速平方（线性回归） | `s² = speedSlope·R² + speedIntercept`，`s = sqrt(s²)` | `Params.speedModel`（`SpeedModel`） |
| M3 / M6 | 仰角 → 俯仰舵机位置（分段线性插值） | 按标定点 `(posᵢ, αᵢ)` 线性插值 | `Params.pitchInterp`（`PitchInterpModel`） |

- 射程 `R` 一律先钳到该球模型的 `[minRange, maxRange]`，**区间外取端点值，不做外推**。
- M3/M6 的 `pitchPosPoints` 必须按升序、与 `pitchDegPoints`（实测仰角，deg）一一对应，至少 2 点；α 超出表端点时取端点位置。
- 解算出的俯仰位置再按 `Params.pitchQuantStep`（默认 0.005）量化，避免射程噪声让目标逐帧微跳、反复重置俯仰到位计时。
- 静态块示例（**数值为占位，必须实机标定**）：

```java
BIG_PARAMS.pitchCot.minRange = 30.0;
BIG_PARAMS.pitchCot.maxRange = 85.0;
BIG_PARAMS.pitchCot.cotSlope = -0.012;
BIG_PARAMS.pitchCot.cotIntercept = 1.31;
// 转速模型 s² = k·R² + n：以下为占位（0），需按平方模型重新拟合
BIG_PARAMS.speedModel.speedSlope = 0.0;
BIG_PARAMS.speedModel.speedIntercept = 0.0;
BIG_PARAMS.pitchInterp.setPitchPoints(
        new double[]{0.20, 0.35, 0.50},     // 舵机位置（升序）
        new double[]{70.0, 61.0, 52.0});    // 对应实测仰角 (deg)
```

**契约与陷阱**：

- `getMaxPitch()` 取 M3/M6 标定表位置的最大值（表为空/非法时回退 `pitchMax`），用于无效定位时的安全姿态。
- 任一模型非法（长度不足、非有限值、`minRange ≥ maxRange`）时 `solveAtRange()` 退化为 `pitchMax` + 转速 0，即**不会自动发射**——这是"未标定"的典型症状，先把 6 个模型填齐。
- 标定顺序：先用 `PitchInterpCalibration` 标 M3/M6，再用 aimcalib（`AimModelCalibrationTuner`）采集带 α/cot 的样本，程序外拟合 M1/M2/M4/M5。

### 3.5 转速与钳制

```math
m = \text{speedSlope}\cdot \hat d^{\,2} + \text{speedIntercept},\qquad
n^\* = \operatorname{round}\!\left(\sqrt{\max(m,\ 0)}\right),\qquad
\hat d = \operatorname{clamp}(d,\ \text{minRange},\ \text{maxRange}),\qquad
n = \operatorname{clamp}(n^*,\ 0,\ \text{speedMax})
```

`d̂` 是**钳到该球转速模型标定区间内**的射程：模型只在标定区间内成立，区间外取边界值而不外推。

`speedMax` 来自该发射器的 `FlywheelParams`（BIG/SMALL 各自独立）；目标变化小于 `speedDeadband` 时不刷新，避免位姿噪声反复清零飞轮稳态计数。

自动**发射**路径还会叠加射速微调：

```java
int autoFireSpeed(int solvedSpeed) {
    double trim = HypParams.autoFireSpeedTrim;                 // 默认 0
    trim = Math.max(-150, Math.min(150, trim));                // 钳 ±150 tick/s
    return Math.max(0, solvedSpeed + (int) Math.round(trim));
}
```

微调只作用于"解算 + 发射"这一条路径；预载转速由 §5 单独决定，仰角与平转目标不受影响。

### 3.6 两侧独立，无共享平转角

两侧各有独立舵机与独立编码器，**不存在"共同下发角"**：

- 大球只用自己的 `C_s = shooterGroundPos(pose, RelPosBig)` 求平分线与射程；
- 小球只用自己的 `C_s = shooterGroundPos(pose, RelPosSmall)`；
- 两者之间没有优劣角平分（旧的"两炮口方位单位向量求和"公式已删除），也无需再做夹角退化判定（`atan2(0,0)` 风险由 §3.2 的单侧退化分支覆盖）。

唯一"共享"的是**球门**（`RobotPosition.getGoalPose()`）与"哪一侧允许发射"（`TeleOpMainBase.AimMode`）。

### 3.7 算例

设车位于 `p = (0, 0)`、`θ = 0`，球门在 `g = (72, 0)`（正前方 72 in），半宽 `H = 10 in` → `E± = (72, ±10)`；
`RelPosBig = (-2.362, -4.173)`、`RelPosSmall = (-2.362, 4.567)`。

**大球**：`C_s = (-2.362, -4.173)`

- `u+ = (74.362, 14.173)/75.70`、`u− = (74.362, -5.827)/74.59`
- `w ≈ (1.9794, 0.1091)` → `β ≈ 3.16°` → `yaw_Big ≈ 3.16°`，`|yaw| ≤ 90°` ⇒ 可行
- 射程：`d = 74.362 / cos 3.16° ≈ 74.5 in`

**小球**：`C_s = (-2.362, 4.567)`

- `u+ = (74.362, 5.433)/74.56`、`u− = (74.362, -14.567)/75.77`
- `w ≈ (1.9787, -0.1194)` → `β ≈ -3.45°` → `yaw_Small ≈ -3.45°`，可行
- 射程：`d = 74.362 / cos 3.45° ≈ 74.5 in`

两侧各自朝球门中心略微"内收"是几何结果（炮台在球门中心线两侧），不需要任何人为内收偏置。

**后续解算**（以大球为例，射程先钳到该球模型区间 `[15, 65]`）：

- `R̂ = clamp(74.5, 15, 65) = 65`
- M1：`cot α = 0.009089 × 65 + 0.059100 ≈ 0.6499` → `α ≈ 57.0°`
- M2：`s² = 128.299 × 65² + 2119782 ≈ 2.662e6` → `s ≈ 1632 tick/s`（0 ≤ s ≤ `speedMax`）
- M3：由 α 反查俯仰舵机位置（按标定表插值）

---

## 4. 自动发射门控（扳机逻辑）

### 4.1 无有效定位的安全分支

若 `RobotPosition` 不存在，或 `pose` / `goal` 的 `x` / `y` / `heading` 有任何非有限值（NaN/Inf），走安全分支：

- 平转保持上一帧目标（不再重新瞄准），仍每帧写舵机；
- 本侧 `speed = 0`、`pitch = getMaxPitch()`、扳机**关闭**；
- `autoYawFeasible = false`，`update(...)` 返回 `false`。

### 4.2 本帧目标分配（每侧独立）

优先级（[Turret.resolveTarget](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)，分支顺序不可调整）：

| 条件 | 速度 / 仰角 |
| --- | --- |
| `forceRelease` | 解算值 `sol.speed` / `sol.pitch`（扳机强制释放，无视就绪与不可达） |
| 否则 `!autoYawFeasible` | **保持上一帧**速度与仰角（不重新装填，等炮台转回来） |
| 否则 `allowFire && sol.rangeValid` | 解算值 + `HypParams.autoFireSpeedTrim`（钳 ±150 tick/s） |
| 否则（不允许发射 / 射程无效） | **预载规则** `preloadFor(...)`（见第 5 节） |

### 4.3 就绪与发射（单侧）

先下发机构目标，拿到本帧机构就绪，再做扳机决策：

```java
boolean mechReady = shooter.updateMechanisms(t.speed, t.pitch);

boolean canFire   = autoYawFeasible && yawReady && mechReady && sol.rangeValid;
boolean yawHoldOk = autoYawFeasible && yawReady;
```

即"可发射"必须同时满足：**指向可达** + **平转到位** + **飞轮与俯仰到位** + **射程有效**。其中：

- `yawReady`：`YawController.update(...)` 的返回值 = 编码器实测角连续 `onTargetFrames` 帧落在 `onTargetToleranceRad` 内（见 §7.2）；
- `mechReady`：`Shooter.updateMechanisms(...)` 的返回值 = `isReady()`，即
  `targetSpeed > 0 && calculator.isSettled() && (now − pitchCommandTime) ≥ pitchSettleTime`。
  俯仰舵机无位置反馈，只能用"目标变更后经过 `pitchSettleTime`（0.25 s）"近似到位；飞轮用误差带稳态判据（连续 10 帧）。

**⚠️ 由此推出的行为边界**：`isReady()` 依赖 `FlywheelCalculator.isSettled()`（连续 10 帧在误差带内），而目标转速只在解算值变化超过 `speedDeadband = 20 tick/s`（对应射程约 0.6 in）时才刷新。**底盘一移动，射程逐帧变化就会不断刷新目标转速、清空稳态计数，可发射状态永远不成立**——当前实现只支持"停车发射"：行驶中（run-and-gun）在数学上不可能进入可发射状态，扳机只能靠 `fireHoldTime` 的保持窗口断续续上。这是 `speedDeadband` 与 `isSettled` 的耦合结果，不是标定问题；底盘原地旋转同理（`θ` 一变，两侧 `yaw` 目标就变）。

### 4.4 最短释放保持 `fireHoldTime`（每实例一个 `TriggerGate`）

```java
double holdSec = fireHoldTimeOverride > 0 ? fireHoldTimeOverride : fireHoldTime;
gate.update(triggerOn && forceRelease, triggerOn && allowFire, autoYawFeasible,
        canFire, yawHoldOk && sol.rangeValid, nowSec, holdSec);
shooter.setTrigger(gate.isFired());
if (gate.justReleased()) { resetBallCount(); }
```

`TriggerGate.update` 内部的分支顺序（`forceRelease` 优先于 `!allowFire || !feasible`）：

| 条件 | 动作 |
| --- | --- |
| `forceRelease` | `fired = true`，保持窗口清零（松手当帧即由下一分支关闭） |
| `!allowFire \|\| !feasible` | `fired = false`，保持窗口清零 |
| `canFire` | `fired = true`，窗口推到 `now + holdSec` |
| 否则 | `fired = yawHoldOk && now < holdUntil` |

要点：

- 一旦开始释放，**至少连续释放 `fireHoldTime`（0.15 s）**，条件中断时先看截止时刻，超时才关闭。
- 目的：自动瞄准下转速随射程逐帧重算，`speedDeadband = 20 tick/s` 只能吸收小抖动，边界附近 `isReady()` 会真假交替；若每帧重判，扳机舵机会逐帧开合、打断装填。
- **保持窗口只吸收"转速/俯仰就绪"的抖动，不吸收"指向失效"**：窗口内仍要求 `yawHoldOk`。否则球门切换（HIVE 翻转 → 目标跳变近 180°）或底盘持续转动时，只要出现一帧就绪，扳机就会被连续打开整个保持时长——120°/s 下 0.15 s 相当于约 **18° 偏角**出球。
- **立即关闭的四种情况**（不进保持窗口）：取消 `allowFire`、`autoYawFeasible` 变假、平转未到位（`yawReady` 假）、强制释放松手。
- 0.15 s 参考舵机单次动作时间，`fireHoldTime` 应 **≥ 舵机行程时间**，否则保持无意义。
- 自动阶段可由上层 Action 用 `setFireHoldTimeOverride(sec)` 临时改一侧的保持时长；`stop()` 会清回复全局值。
- 下降沿（`gate.justReleased()`）用于清空球道计数（`RobotPosition.resetBallCount()`），与扳机决策共用同一真值来源。

### 4.5 返回值的语义

`update(allowFire, preload, forceRelease)` 的返回值就是本侧本帧的 `canFire`（**是否具备发射条件**：平转到位 + 机构就绪 + 射程有效），与 `allowFire` 和强制释放无关；**本帧是否真的扣了扳机**看 `isFiring()`（遥测 `Big Auto fired` / `Small Auto fired`）。上层若要用"已发射"做状态机，请用 `isFiring()`，不要拿返回值代替。

---

## 5. 预载（Preload）规则

`allowFire == false`（或该侧射程无效）时按 [preloadFor](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java) 决定本侧的速度与仰角：

| 条件 | 速度 | 仰角 |
| --- | --- | --- |
| 射程 < `minRange`，或车辆位于不可发射区（`HypParams.NoShootArea != null && Contains(x, y)`） | `min(near.speed, preSpeedMax)`（预载关闭时 0） | `minRange` 处解算位置 |
| 射程 > `maxRange` | `preSpeedMax`（预载关闭时 0） | `maxRange` 处解算位置（该发射器最远有效射程对应的最高舵机位） |
| **区间内** | `min(sol.speed, preSpeedMax)`（预载关闭时 0） | **解算位置 `sol.pitch`** |

设计意图：

- **预载关闭只停飞轮**：仰角仍按上表驱动，目标不跳变，恢复预载时无需重等 `pitchSettleTime`。
- **近端/禁射区**：用最近有效射程的解算姿态预载，保证离开后重新出球的准备时间最短。
- **远端**：用最远有效射程的仰角 + 最大预载转速，避免按钳制后的端点转速"假预载"。
- **射程门控**：`ShotSolution.rangeValid == false` 的一侧只预载、不发射（`forceRelease` 仍可越过）。
- 预载是**逐侧独立**的：`BIG` 模式下小球仍按自己的平分线与射程预载，只是不释放扳机。


---

## 6. 手动瞄准（三种 YawMode）

手动不是"给绝对角度"，而是**把摇杆的角速度积分成一个被维持的角度**，再按模式映射成车体相对 yaw。入口 [updateManual](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)，两侧各自调用（`yawRate` 共用、俯仰/转速/扳机可分别给）。

### 6.1 速率积分

```math
manualAngle \mathrel{+}= \omega \cdot \Delta t
```

- `dt = now − lastManualTime`；首帧（`lastManualTime == 0`）、`dt ≤ 0` 或 `dt > 0.1 s` 时用标称值 **0.02 s**，防止一次积分大跳变。
- 首帧先用编码器实测角初始化（`rebaseManualAngle(measuredYaw(), ...)`，底层是 `YawController.getMeasuredYaw()` 的**立即采样**），保证**上电瞬间目标 = 当前实际角度**，不会猛转。
- 摇杆回中 → `ω = 0` → 角度保持不变（与底盘的速度控制同构）。TeleOp 中 `ω = −stickX × maxYawRate(120°/s)`。

### 6.2 三种模式

| 模式 | 被维持的量 `manualAngle` | 映射到车体相对 yaw | 越过限位的行为 |
| --- | --- | --- | --- |
| `RELATIVE` | 车体相对 yaw 本身 | 直接使用 | **饱和钳制**到本侧 ±`getYawRange()`（`bigYawRange` / `smallYawRange`） |
| `ABSOLUTE` | 场地绝对朝向 | `out = clampToRange(manualAngle − θ)` | 输出钳制 + **只回写 2π 折算** |
| `GOAL` | 相对球门方位的偏差 | `out = clampToRange(bearing + manualAngle)` | 输出钳制 + **只回写 2π 折算** |

`bearing = goalBodyYaw(pose, goal)`，即**本炮台**指向球门的角平分线（`AimGeometry.bisectorToGoalYaw`，与自动瞄准同一公式，但 [独立实现](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)，只读几何、不写自动解算状态）。退化时（平分线返回 `NaN`）**保持上一帧有效方位**；从未有效（进入 GOAL 首帧即退化）则把当前平转目标**锁存**为基准，此后不再回读 `getTargetYaw()`。不能每帧回读：它正是本函数返回值经 `clampManualAngle` 钳制后的结果，会形成 `bearing ← 上一帧输出` 正反馈——GOAL 模式每帧把 `manualAngle` 回写为 `out − bearing` 使偏移量被锁定不再吸收，摇杆回中后目标仍按该偏移量逐帧自增并撞向本侧 ±`getYawRange()`。锁存后 `bearing` 为常量，退化为 `T = C + m`，只有摇杆能改变目标。

实现见 [clampManualAngle](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)：

- **REL 必须饱和，不能折叠**。`manualAngle` 就是相对 yaw，撞限位后再推一步若"折到另一端"，炮台会反向整圈扫回，推杆方向也反转。所以用 `clampAngle`（纯饱和）。
- **ABS/GOAL 只回写 2π 折算，不回写钳制值**：`manualAngle = normalize(raw) − offset`，其中 `raw = manualAngle + offset` 是**未钳制**的期望相对 yaw。`normalize` 只消去 2π 歧义，锁定语义不变，状态每帧有界；若改成回写钳制后的输出（`out − offset`），一旦 `|raw| > getYawRange()`，锁定的场地朝向就被永久改写成限位方向——车体转回可达区间后炮台仍指向错误方向，表现为「ABS 锁不住绝对方向」。
- **ABS/GOAL 缺定位**（`pose == null` 或 `goal == null`）：只做折算 + 钳制输出，**不写回状态**。

### 6.3 模式切换的连续性

`setManualYawMode(mode)`（[Turret.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Turret.java)）在 `manualInitialized` 后执行 `rebaseManualAngle(yawController.getTargetYaw(), pose, goal)`：

- 以**上一帧已钳制的目标**为基准换算新的被维持量 → 切换瞬间下发目标**连续，不跳变**；
- `rebaseManualAngle` 只在换算基准上做加减 θ / bearing，不会换到不可达角度；
- 两侧需**同步切换**（`turretBig.cycleManualYawMode()` + `turretSmall.cycleManualYawMode()`），否则遥测与手感不一致。

循环顺序：`RELATIVE → ABSOLUTE → GOAL → RELATIVE`（`cycleManualYawMode()`）。

自动 → 手动切换时：`Turret.update(自动)` 会把 `manualInitialized = false`；再次进手动时用**实测角**重新初始化，避免沿用上一次手动的 `manualAngle` 造成一帧大角度突跳。

### 6.4 模式选择的实战建议

| 场景 | 推荐模式 |
| --- | --- |
| 想固定炮口相对车身的朝向（例如贴墙扫射） | `RELATIVE` |
| 车体在转、炮口要锁死某个场地方向（例如锁定球门侧） | `ABSOLUTE` |
| 车体乱转，只想微调"相对球门偏左/偏右" | `GOAL`（偏差 0 时与自动瞄准同向） |

---

## 7. 平转执行器 `YawController`：舵机直写 + 绝对编码器判到位

每个实例对应一侧炮台，持有 1 个舵机（`yawBig` / `yawSmall`）与 1 个绝对模拟编码器（`encoderBig` / `encoderSmall`，`AnalogEncoder` 包在 `AnalogInput` 上）。**没有 PID、没有前馈、没有 tick、没有折返抑制**：

- 目标角按静态标定换算成**舵机位置**直接下发，位置保持由舵机内部完成；
- 到位与否由**编码器实测角**判定；
- 硬件采样点唯一：`update(double)` 内每帧一次 `encoder.update()`。

### 7.1 目标换算

```math
\text{pos} = \operatorname{clamp}\!\left(\text{servoZeroPos} + \frac{yaw}{\text{servoRadPerPos}},\ \text{servoMinPos},\ \text{servoMaxPos}\right)
```

```math
\text{measuredYaw} = \operatorname{normalize}\!\left(\text{encoderDir}\cdot\frac{\text{encAngle} - \text{encoderZeroRad}}{\text{encoderRadPerYaw}}\right)
```

```math
\text{error} = \operatorname{normalize}(\text{targetYaw} - \text{measuredYaw})
```

- `servoRadPerPos` 单位是 **rad / 舵机位置**，含方向符号；非法（0 / 非有限）时按 1.0 保护，避免除零。
- `encoderRadPerYaw` 是**编码器转过角度 / 炮台转过角度**的传动比，必须满足
  $$\lvert \text{encoderRadPerYaw} \cdot \text{bigYawRange} \rvert \le \pi \qquad (\text{小球侧用 } \text{smallYawRange})$$
  否则编码器单圈内出现**多解**（同一编码器读数对应两个炮台角），实测角会跳变到错误分支。
- `encoderDir = ±1` 只负责翻转方向，不改比例。
- 编码器角度由 `AnalogEncoder(input, encVoltMin, encVoltMax, encoderAlpha)` 从电压归一化而来；两侧各自的电压标定与 EMA 系数见 §7.4。
- `bigEncVoltMin/Max`、`smallEncVoltMin/Max` 与 `encoderAlpha` **运行期修改即时生效**（`update()` / `getMeasuredYaw()` 会检测这些 `@Config` 是否变化并重建 `AnalogEncoder`），但重建会重置编码器 EMA 滤波状态，标定后需复测几帧再读数确认。

### 7.2 到位判据与死区

`update(double targetRad)` 每帧：

1. 非有限目标 → `stop()` 并返回 `false`（不写舵机）；
2. 目标饱和钳制到本侧 ±`getYawRange()`（`bigYawRange` / `smallYawRange`）；
3. **目标死区**：与上一次**已下发**目标的差 ≤ `targetDeadbandRad`（默认 0.005 rad ≈ 0.29°）时不刷新目标，抑制位姿噪声引起的舵机高频微动；刷新后再换算并写舵机位置；
4. **每帧写一次舵机位置**（重复写同值不产生动作）；
5. **每帧唯一一次** `encoder.update()`，得到 `measuredYaw` 与 `error`；
6. `|error| ≤ onTargetToleranceRad`（默认 0.03 rad ≈ 1.7°）连续 `onTargetFrames`（默认 3）帧才返回 `true`，否则计数清零。

`stop()` **只清到位计数与误差状态，不向舵机写位置**（舵机保持最后指令）。需要回正时先 `update(0)` 或 `Turret.updateStow()`，再 `stop()`。这也是"**`updateStow()` 必须每帧调用**"的原因：舵机靠位置指令保持，停止更新后会停在最后指令处。

### 7.3 为什么没有 PID / 折返抑制

- **位置保持已在舵机内部完成**：舵机接收的是位置指令而非功率，外部再叠一层位置闭环只会与内部环打架。
- **机械行程 ±90° 内表示唯一**：`+90°` 与 `−90°` 是相反朝向，不存在"跨 ±π 折返"的歧义，误差再用 `normalize(...)` 消去 2π 环绕即可，因此不需要任何跨缝迟滞。
- **没有速度/加速度前馈**：代价是"指向跟随"完全由标定关系决定——`servoRadPerPos` 或 `encoderRadPerYaw` 标错会线性地表现为"目标越远偏得越多"（§9 第 1 步的校验据此判定）。
- **到位判据只看编码器**：`yawReady` 是"实测角连续 3 帧进容差"，与舵机是否收到指令无关；因此**编码器线松/掉电/读数卡死**会表现为"永远不到位 → 永不自动发射"，见 §12。

### 7.4 参数表（`@Config`，FTC Dashboard 的 `YawController` 分组实时可调）

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `bigServoZeroPos` / `smallServoZeroPos` | 0.5 / 0.5 | 该侧 `yaw = 0` 时的舵机位置（占位，须标定） |
| `bigServoRadPerPos` / `smallServoRadPerPos` | π / π | 每 1.0 舵机位置对应的炮台转角 (rad，含符号)（占位，须标定） |
| `bigServoMinPos` / `bigServoMaxPos` | 0.0 / 1.0 | 大球舵机允许位置区间（机械限位保护） |
| `smallServoMinPos` / `smallServoMaxPos` | 0.0 / 1.0 | 小球舵机允许位置区间 |
| `bigEncoderZeroRad` / `smallEncoderZeroRad` | 0.0 / 0.0 | 该侧 `yaw = 0` 时的编码器角度 (rad，`[0, 2π)`)（占位，须标定） |
| `bigEncoderRadPerYaw` / `smallEncoderRadPerYaw` | 1.0 / 1.0 | 编码器/炮台传动比，须满足 `|ratio·bigYawRange| ≤ π`（小球侧用 `smallYawRange`）（占位，须标定） |
| `bigEncoderDir` / `smallEncoderDir` | 1.0 / 1.0 | 编码器方向（±1） |
| `bigEncVoltMin` / `bigEncVoltMax` | 0.014 / 3.239 | 大球编码器电压标定（白：min/max）；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `smallEncVoltMin` / `smallEncVoltMax` | 0.013 / 3.236 | 小球编码器电压标定（蓝：min/max）；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `encoderAlpha` | 0.8 | `AnalogEncoder` 内置角度 EMA 系数；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认 |
| `bigYawRange` | π/2 | 大球侧平转目标钳制范围（rad，取绝对值）；目标超出本侧范围时 `autoYawFeasible=false`，不发射 |
| `smallYawRange` | π/2 | 小球侧平转目标钳制范围（rad，取绝对值）；目标超出本侧范围时 `autoYawFeasible=false`，不发射 |
| `targetDeadbandRad` | 0.005 | 目标死区 (rad) |
| `onTargetToleranceRad` | 0.03 | 到位容差 (rad)，约 1.7° |
| `onTargetFrames` | 3 | 到位消抖帧数 |

读取接口：`getTargetYaw()`（已钳制目标）、`getCurrentYaw()`（上次 `update` 实测）、`getMeasuredYaw()`（**立即采样**，仅供手动模式首帧初始化）、`getError()`、`getServoPos()`、`getEncoderAngle()`、`getSide()`、`getYawRange()`（本侧 `bigYawRange` / `smallYawRange` 的绝对值）、`isOnTarget()`。

设备名常量：`YawController.SERVO_BIG` / `SERVO_SMALL` / `ENCODER_BIG` / `ENCODER_SMALL`。

---

## 8. 飞轮速度环

参数集中在 [FlywheelParams](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utility/Shooter/FlywheelParams.java) 的 `BIG` / `SMALL` 两份实例，`Shooter` 每帧 `params.flywheel.applyTo(calculator)` 后调用一次 `calculate(...)`：

```math
\text{duty} = s\,(k_S\operatorname{sgn}\omega^\* + k_{ff}\omega^\*) + k_P(\omega^\*-\omega_f) + k_I\!\int(\omega^\*-\omega_f)
```

`s = 电压归一化系数`（`useVoltageNorm`，以 `vBusNominal = 12 V` 为基准，`[vScaleMin, vScaleMax] = [0.85, 1.25]` 限幅，`tauBus = 1.0 s` 低通）。

`Shooter.update` 中与本指南直接相关的量：

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `speedDeadband` | 20 tick/s | 目标差小于该值不刷新目标，避免位姿噪声反复清零稳态计数（≈0.6 in 射程，是"行驶中打不了"的直接原因，见 §4.3） |
| `pitchCot` | 已标定（大球 15~65 in / 小球 20~60 in） | M1/M4 射程→仰角余切回归；模型未标定 ⇒ 永不自动发射 |
| `speedModel` | 已标定（大球 15~65 in / 小球 20~60 in） | M2/M5 射程→转速平方线性回归 |
| `pitchInterp` | 大球 11 点（0.0~1.0）/ 小球 6 点（0~0.5） | M3/M6 仰角↔舵机位置分段线性插值；至少 2 点、按 pos 升序，空表 ⇒ 永不自动发射 |
| `pitchQuantStep` | 0.005 | 俯仰目标量化步长，避免目标逐帧微跳反复重置 `pitchSettleTime` |
| `pitchMin` / `pitchMax` | 0.0 / 1.0（小球 `pitchMax = 0.5`） | 机械行程：手动摇杆映射到该区间，自动解算位置也被钳进该区间 |
| `preSpeedMax` | 大球 1700 / 小球 1850 tick/s | 预载转速上限；解算超过它就退化为「该转速 + 解算仰角」 |
| `pitchSettleTime` | 0.25 s | 俯仰目标变更后的近似到位时间（舵机无位置反馈） |
| `triggerOnPos` / `triggerOffPos` | 大球 0.4 / 0.65；小球 0.3 / 0.55 | 扳机释放 / 关闭的舵机位置 |
| `settleFrac` | 0.02 | 稳态判据的误差带宽（相对目标转速） |
| `settleFrames` | 10 帧 ≈ 0.1 s | 连续误差在带内才算 `isSettled()` |

转速上限 `speedMax` 不在这里，而在 `FlywheelParams`（`BIG` / `SMALL` 各自 2000）。

任一连续模型非法（系数非有限、`minRange ≥ maxRange`、插值表不足 2 点）时自动瞄准退化为"最高仰角 + 转速 0"，`isReady()` 因 `targetSpeed == 0` 恒为假，表现为**永不自动发射**——这是模型未标定的典型症状。

`telemetryDetailed = true` 可展开飞轮控制量分解（`kS` 项、`kff` 项、P 项、I 项、电压系数等），用于整定与复盘。

---

## 9. 自动标定流程

按顺序做，前一步不通过不要做下一步。

### 第 1 步：平转标定 —— `TurretPanCalibration`

OpMode：`TurretPanCalibration`（[文件](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/TurretPanCalibration.java)，`@Config @TeleOp(name="TurretPanCalibration", group="Tests")`）

它**不实例化 `Turret`**：直接驱动两个平转舵机、读回两个绝对编码器，避免飞轮/扳机/俯仰介入。

| 手柄 / Dashboard | 功能 |
| --- | --- |
| Dashboard `bigTestPos` / `smallTestPos`（默认 0.5） | 每帧写入对应舵机位置 |
| GP1 左摇杆 X | 微调大炮台位置（`stickGain = 0.0015` 位置/帧，并**回写**静态字段） |
| GP1 右摇杆 X | 微调小炮台位置（同上） |

遥测（每侧）：舵机位置、编码器电压、编码器角度、按当前参数换算的 `expectedYaw` / `measuredYaw`。

三步标定：

1. **零位**：小幅摆动舵机，找到炮口朝车头（`yaw = 0`）的位置 →
   回填 `bigServoZeroPos` / `smallServoZeroPos`；读该处编码器角度 →
   回填 `bigEncoderZeroRad` / `smallEncoderZeroRad`。
2. **比例与方向**：给一侧舵机一个已知位置增量（如 0.25），用角度尺/几何关系读出炮台实际转角 Δyaw →
   `servoRadPerPos = Δyaw / Δpos`（方向不对取负）；
   同时读编码器角度变化 Δenc → `encoderRadPerYaw = Δenc / Δyaw`（方向不对改 `encoderDir`）。
   ⚠️ 必须满足 `|encoderRadPerYaw · bigYawRange| ≤ π`（小球侧同理用 `smallYawRange`），否则编码器单圈多解。
3. **限位**：把 `servoMinPos` / `servoMaxPos` 设为机械安全区间（左右各留余量）。

**校验**：在覆盖行程的两三个位置比较遥测的"期望 yaw"与"实测 yaw"，偏差应小于 `onTargetToleranceRad`（≈1.7°）；若偏差随位置**线性增大**，说明 `servoRadPerPos` 或 `encoderRadPerYaw` 没标定好。

回填方式：把标定值写进 [YawController.java](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/YawController.java) 对应静态字段的默认值，或在 Dashboard 中保持。

> 平转在旧电机方案下曾有三套标定 / 整定程序（开环方向与 tick 比例、位置环整定、tick 比例换算），均已删除，**已由 `TurretPanCalibration` 取代**（新方案没有 tick、没有位置环参数可整）。

### 第 2 步：手动联调 —— `TurretManualTest`

OpMode：`TurretManualTest`（[文件](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/TurretManualTest.java)）

| 手柄 / Dashboard | 功能 |
| --- | --- |
| GP2 左摇杆 X | 平转**目标角**（`targetYaw = −stickX × max(bigYawRange, smallYawRange)`，直接位置控制，两侧同名目标，各自再按本侧范围钳制） |
| Dashboard `targetPitchBig` / `targetPitchSmall` | 大球 / 小球俯仰舵机位置 |
| GP2 十字键 上/下 | 大球转速 ±`speedStep = 100` |
| GP2 十字键 左/右 | 小球转速 ±`speedStep` |
| GP2 RB / LB | 大球 / 小球扳机（按住释放） |
| GP2 RT | intake（`sweeperMotor`）功率直通 |

检查项：摇杆打到限位时是否**停住而不是绕整圈**、`Fire ready big/small`（两侧 `update` 的返回值 = 平转到位 + 机构就绪）是否随转速到位变真、电池电压跌落时飞轮是否仍能到位。两侧平转应**完全独立**：单独推摇杆时两侧同步走同一目标角，但各自用自己的舵机/编码器到位。

> 注：本 OpMode 直接下发**目标角**（`−stickX × max(bigYawRange, smallYawRange)`），不经过 `updateManual` 的速率积分与三模式，因此 `RELATIVE / ABSOLUTE / GOAL` 的验证要在 `TeleOpMainBase`（GP2 X 循环）里做。

### 第 3 步：射程-转速模型标定 —— `AimModelCalibrationTuner`

OpMode：`AimModelCalibration`（group `Tuning`，[文件](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/Tuning/AimModelCalibrationTuner.java)）

**主控（GP1）**

| 按键 | 功能 |
| --- | --- |
| 左摇杆 / 右摇杆 X | 底盘平移 / 旋转 |
| LB / RB | 集球器 吃球 / 输出 |
| A | 重新视觉复位（采集 `CALIB_DURATION_MS` 的 MT1 均值覆盖定位） |
| X | 切换有头/无头模式 |
| B | 切换炮台：保持 0° ⇄ 指向球门 |
| Y | 切换「自动参数」：每帧用 `Shooter.solve` 的仰角 + 转速驱动炮台（随射程实时刷新），忽略 Dashboard 发射参数 |
| 十字键 左 / 右 / 上 | 允许释放侧别：小球 / 大球 / 共同（本程序内部自己的枚举，只决定扣哪一侧扳机） |
| 十字键 下（按住） | 释放当前允许的扳机（小球 → 小球、大球 → 大球、共同 → 两侧；上升沿记一发） |

本 OpMode **不使用副控**。指向球门时，平转只按"该侧发射器 → 球门点"的**点方位**取（大球 / 小球各自 `bodyYawToGoal`），共同模式取两个点方位的劣角平分线（`AimGeometry.bisectorYaw`，超出本侧 `getYawRange()` 时钳制）——标定需要确定的射程点，因此**不使用**运行时的端点半分线。

**仰角与转速**：默认由 Dashboard 的俯仰位置参数（大球 / 小球）与转速目标（大球 / 小球）给定；开启「自动参数」（Y）后改用模型解算值。

流程：

1. **先标定 M3/M6**：Dashboard → `PitchInterpCalibration` → 把大/小球分别摆到若干舵机位置，用量角器量出 α，按 `A`（大球）/ `B`（小球）记录；两球的表分开存储。
2. Dashboard → 打开 `AimModelCalibration` → 点 **Start**（先开 Logging）。
3. 上电时把车放在 `HypParams.ResetPoseRed/Blue` 对应的位置（A 视觉复位的参照点）。
4. 把两侧俯仰位置设成 M3/M6 标定点表中的位置（运行中可实时改）。
5. 把车开到覆盖各球有效射程（大球 15~65 in、小球 20~60 in）的多个距离（大球至少 6 个点，含区间两端与中间），每个距离调转速直到稳定命中；出球用主控十字键下（按住），用十字键左/右/上选择只打小球 / 只打大球 / 两侧都打。
6. 每发样本自动记录：`range / targetSpeed / actualSpeed / pitchPos / pitchDeg / cot(pitchDeg) / aimErrorDeg / ready / busV`（α 与 cot 由该球现有 M3/M6 换算）。
7. **Stop** → 导出 CSV（Dashboard Logging）。程序外筛选样本并做最小二乘：

   ```text
   (!requireSettled || ready) && |aimErrorDeg| <= 2.0°
   M1/M4：x = range, y = cot(pitchDeg) → cotSlope / cotIntercept
   M2/M5：x = range², y = targetSpeed²  → speedSlope / speedIntercept
   ```

   > 本程序已不再提供「命中」标记，样本筛选只能依据 `ready` 与 `aimErrorDeg`；需要按命中筛选时，
   > 请用 CSV 的时间戳与录像/人工记录对照。

8. 把 `cotSlope/cotIntercept`、`speedSlope/speedIntercept` 与 M3/M6 的 `pos/deg` 数组抄回 [Shooter.java 静态块](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Controllers/Turret/Shooter.java)。两个 OpMode 都**不会**自动写回（`PitchInterpCalibration` 运行中写入仅当次有效）。

大球、小球各自独立：M1/M2/M3 与 M4/M5/M6 的参数不得共用。

注意事项：

- 每次打点前先确认**平转已到位**（遥测 `Big AutoYaw on target` / 小球同理、`aimErrorDeg` 在容差内）。
- `requireSettled = true` 时只接受发射瞬间飞轮已稳定的样本；若飞轮整定不理想可临时设 false，但回归结果偏差会变大。
- 每个发射器最多保留 `maxShotsKept = 60` 发（超出丢最旧），标定中途不必重启。
- 同一组样本**不要在中间改俯仰位置**：M1 的 y 值依赖当前 pos 换算出的 α，跨位置混采会把模型拟合错；换位置就换一组数据。

### 第 4 步：`RelPosBig` / `RelPosSmall`

这两个值决定各炮台"平分线观察点"的位置，量级很小（几英寸），但有两个实际作用：

1. 两侧平分线各自不同（§3.7 算例中的 ±3° 量级差）；
2. `GOAL` 手动模式的 `bearing` 基准；极近距离（< 20 in）时射程差异也会显现。

标定方法（任一）：

- **卷尺法**：以机器人几何中心为原点，量发射器旋转中心的车体坐标 `(x前, y左)`，直接填 `RelPosBig/Small`（注意 `y` 向左为正）。
- **指向法**：车停在已知位姿，把炮台转到使炮口对准远处一个已知场地坐标的目标，用测得 `yaw` 反解出 `RelPos`（两条不同方向的观测即可三角定位）。

### 第 5 步：整机验收

在 `TeleOpMainBase` 里按第 10 节的比赛操作跑一遍：自动瞄准 → 等 `Fire ready big/small` 变真 → 按住 A 发射；确认多个距离档都命中、两侧平转各自到位、电池跌到 11 V 仍能到位。

---

## 10. 比赛操作（`TeleOpMainBase`）

OpMode：[TeleOpMainBase](file:///d:/github/Team19725_BIOBUZZ/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OpModes/CompetitionOpmode/TeleOpMainBase.java)

> 主控（GP1）管底盘 / 吃球 / 定位复位，副控（GP2）管炮台与发射。`TeleOpMainBase` 持有 `turretBig` / `turretSmall` 两个独立实例，每帧各更新一次。

### 10.1 主控 GP1（底盘）

| 按键 | 功能 |
| --- | --- |
| 左摇杆 | 平移 |
| 右摇杆 X | 旋转 |
| LT / RT | 按住时车头直接瞄准 `aimGoal(true/false)` 选定的球门：红方 LT = AudienceDown / RT = AudienceUp，蓝方相反；只影响车头，不写回炮台球门 |
| X | 无头模式切换（field-centric / robot-centric） |
| A（按住） | 底盘静止 + 采集视觉位姿；松开用均值复位定位（无有效位姿时回退 `ResetPose`） |
| LB / RB | 集球器 吃球 / 输出 |
| B | 重置球道计数（`RobotPosition.resetBallCount()`） |

### 10.2 副控 GP2（炮台）

| 按键 | 功能 |
| --- | --- |
| **B** | 切换 **AUTO / MANUAL**（默认 AUTO；切换会解除扳机武装） |
| **Y** | 自动瞄准：切换预载（`preload`）；手动瞄准（**按住**）：参数辅助（`updateAutoAssist()`，两侧按自动解算驱动、扳机恒关） |
| **LT / RT（按住）** | 手动选择炮台球门：红方 LT = AudienceDown / RT = AudienceUp，蓝方相反；仅在本帧 MT1 无有效（非 MIDDLE）读数时生效，并保持到下一次有效读数 |
| **X** | 循环手动模式 `RELATIVE → ABSOLUTE → GOAL`（两侧同步） |
| **A（按住）** | **发射键**（自动 / 手动都是它，需已武装）：自动模式 = 允许发射（`allowFire`）；手动模式 = 同时释放两个扳机。**切模式后必须先松开 A 再按下** |
| RB（按住） | **仅自动模式**：强制释放允许发射的一侧（`forceRelease && allowedBig/Small`，无视就绪与平转，也不受武装限制）；被 `AimMode` 屏蔽的一侧仍保持扳机关闭 |
| **十字键 ← / → / ↑（仅自动模式）** | 允许发射侧别：← = `SMALL`、→ = `BIG`、↑ = `BOTH`（边沿触发，见 §3.0） |
| 左摇杆 X | 手动平转角速度（满偏 = ±120°/s，回中停在当前角度；两侧共用同一速率） |
| 左摇杆 Y | 小球俯仰**速率**（`pitchRatePerSec = 0.8 行程/s`，回中即停在当前角度） |
| 右摇杆 Y | 大球俯仰**速率**（同上） |
| 十字键 上/下（仅手动模式） | 大球目标转速 ±100 tick/s |
| 十字键 左/右（仅手动模式） | 小球目标转速 ±100 tick/s |

自动模式调用：

```java
boolean allowedBig   = aimMode != AimMode.SMALL;
boolean allowedSmall = aimMode != AimMode.BIG;
readyBig   = turretBig.update(fireKey && allowedBig, preloadEnabled, forceRelease && allowedBig);
readySmall = turretSmall.update(fireKey && allowedSmall, preloadEnabled, forceRelease && allowedSmall);
```

手动模式调用 `turretBig.updateManual(...)` / `turretSmall.updateManual(...)`，**手动路径不受 `AimMode` 限制**（A 按住同时释放两侧扳机）。

**手动瞄准按住 Y 复制自动参数**：手动路径下按住 Y 时改调 `updateAutoAssist()`（= `update(allowFire=true, preload=true, ..., 扳机抑制)`），
两侧按各自的平分线自动解算实时驱动，俯仰/转速采用**发射解算值**（`resolveTarget` 直接使用 `allowFire` 分支，不按 `preSpeedMax` 预载上限钳制），扳机恒关；
`TeleOpMainBase` 每帧把两侧 `getShooter().getTargetPitch()/getTargetSpeed()` 同步为手动目标。
松开 Y 后不再同步：俯仰/转速原样保持，平转由 `updateManual` 以实测角重新初始化（停在当前自动指向），
直到操作手再推摇杆或按方向键步进。某一侧解算无效（无定位 / 平转超限）时 `isAutoAimReady() = false`，保留该侧原手动目标。
按住 Y 期间 GP2.A 不发射、送球联动也不动作；松开后 A 恢复为手动发射。

**扳机武装（A 键）**：`TeleOpMainBase.fireArmed` 在**启动时**与**每次 B 切模式后**清零，只有 A 松开过一次才重新置位。原因：手动路径的扳机不带就绪门控（`updateManual` 直接 `setTrigger`），若切换瞬间 A 仍按住，会在飞轮未转起来、俯仰未到位时立刻出扳机（空打/卡球）。遥测 `Fire armed (A re-press)` 显示当前状态。

**发射结束清空球道计数**：自动路径在两侧各自的 `TriggerGate` 出现下降沿（`justReleased()`）时调用 `RobotPosition.resetBallCount()`；手动路径用按键边沿。`BallCounter.reset()` 在光路仍被遮挡时把计数置 1 而不是 0，避免该球永久漏计。

**送球联动**：自动模式下 `turretBig.isFiring() || turretSmall.isFiring()` 为真即 `sweeper.setGiveBall()`（以实际释放状态为准，含 `fireHoldTime` 保持窗口）；手动模式用已武装的 `fireKey`。

遥测 `Aim goal side` 显示炮台共享球门；按住 GP1 扳机时车头可能临时指向另一个门，属预期。

### 10.3 自动阶段（Action 驱动）的发射侧别

自动阶段**不存在全局 AimMode**，由调用方直接指定两侧的 `allowFire`：

```java
// AutoAimAction / AutoTurretAimShootWithChassisAction（两套程序族各一份）
boolean bigReady   = turretBig.update(false, preload, false);                    // 大球：只预载
boolean smallReady = turretSmall.update(allowFire && triggerEnabled, preload, false); // 小球：可发射
```

- 大球只做瞄准 + 预载，**扳机恒关**（`allowFire = false`，`forceRelease = false`）；
- 小球按 Action 的 `allowFire` / 触发使能决定是否释放；
- 两侧平转仍各自按平分线独立跟踪（因此底盘移动时两侧都会跟）；
- Action 结束时调用两个实例的 `stop()`；必要时用 `setFireHoldTimeOverride(...)` 临时改该侧保持时长。

### 10.4 操作要点

1. **待机/行进**：AUTO 模式、松开 A、**预载开**（Y）。两侧炮台会预充转速、各自跟球门。
2. **发射**：确认 `Fire ready big/small` 为真（或至少平转到位），**按住 A**；离开发射位立刻松开。需要只打一侧时用十字键 ← / → 设定允许发射侧。
3. **强制释放**只在"机构显示未就绪但确认可以打"的应急场景用，它**无视平转是否到位**，容易打偏。
4. **手动微调**：X 切到 `GOAL` 模式，用左摇杆 X 打相对球门的小偏差，松杆即锁定；`RELATIVE` 适合固定车体相对朝向。
5. **断定位**：A 重置位姿（车身必须放在约定位置）。定位失效时自动瞄准自动进入安全分支（炮口抬起、飞轮停转、不发射）。

---

## 11. 遥测字段速查

`turretBig.setTelemetry()` / `turretSmall.setTelemetry()` 输出（需调用方自行 `telemetry.update()`），两侧前缀分别为 `Big ` / `Small `（**键不冲突**）。

**平转段（`YawController`，每实例 6 行）**

| 字段 | 含义 |
| --- | --- |
| `Big/Small Yaw target (deg)` | 本次下发目标（死区保持后、已钳制） |
| `Yaw current (deg)` | 上次 `update` 的编码器实测角 |
| `Yaw error (deg)` | `normalize(target − measured)` |
| `Yaw on target` | 到位判据（连续 `onTargetFrames` 帧进容差） |
| `Yaw servo pos` | 实际下发的舵机位置 |
| `Yaw encoder (deg)` | 编码器原始角度（`[0, 2π)`） |

**自动瞄准段（`-- Big turret auto aim --`，仅在自动路径下输出）**

| 字段 | 含义 |
| --- | --- |
| `Big AutoYaw target (deg)` | 本侧平分线目标（车体相对；底盘瞄准模式下为 0） |
| `Big AutoYaw feasible` | 目标是否在本侧 ±`getYawRange()`（即 `bigYawRange` / `smallYawRange`）内（且平分线未退化）；超范围时不发射 |
| `Big AutoYaw on target` | 平转是否到位（= `YawController.isOnTarget()`） |
| `Big Auto chassis aim` | 是否处于底盘瞄准模式 |
| `Big Auto preload` | 预载开关 |
| `Big Auto in no-shoot area` | 车辆中心是否位于不可发射区 |
| `Big Auto fired` | 本帧是否**实际**释放扳机（`gate.isFired()`） |
| `Big Auto range (in)` | 解算射程（本帧解算值） |
| `Big Auto pitch` | 解算俯仰位置 |
| `Big Auto speed (tick/s)` | 解算转速（未加 trim、未按预载钳制） |

**手动瞄准段（`-- Big turret manual aim --`，仅在手动路径下输出）**

| 字段 | 含义 |
| --- | --- |
| `Big Manual yaw mode` | 当前 `YawMode` |
| `Big Manual angle (deg)` | 被维持量 `manualAngle` |
| `Big Manual yaw target (deg)` | 本帧下发目标（已钳制） |

**`TeleOpMainBase` 额外字段**

| 字段 | 含义 |
| --- | --- |
| `Aim source` | `AUTO` / `MANUAL` |
| `Auto fire side` | `AimMode`（`BIG` / `SMALL` / `BOTH`），只表示允许发射侧 |
| `Auto allow fire big / small` | 本帧两侧实际传入的 `allowFire` |
| `Preload` | 预载开关 |
| `Fire ready big` / `Fire ready small` | 两侧 `update`/`updateManual` 的返回值（具备发射条件） |
| `Fire armed (A re-press)` | 扳机是否已武装 |
| `Aim goal side` / `Manual assist (Y)` / `Manual yaw mode` / 目标转速与俯仰 | 球门侧别、参数辅助状态、手动目标 |

> **`<设备名> speed target` 是"死区锁存后"的目标值，不是本帧解算值**：`Shooter.updateMechanisms` 只在变化超过 `speedDeadband` 时才刷新它。因此 `Big Auto speed`（解算）与 `<设备名> speed target`（实际下发）最多可永久相差一个死区（约 20 tick/s）。排查"目标转速与射程对不上"时以 `Big Auto speed` 为准。
>
> `Manual …` 三行只在手动模式下出现；`Auto …` 段只在自动模式下出现（两者由同一个 `aimSource` 枚举 `NONE / AUTO / MANUAL` 互斥控制）。

---

## 12. 常见故障排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| 舵机完全不动 | 器件名不符（应为 `yawBig` / `yawSmall`）；`servoMinPos > servoMaxPos` 之类非法区间；目标落在死区内且从未下发过 | 校对 HardwareMap 名称与 §7.4 区间参数；先给一个明显变化的目标（如 ±45°）排除死区 |
| 平转方向与指令相反 | `servoRadPerPos` 符号错 | 取负号（或重做 §9 第 1 步第 2 项），不要改 `encoderDir` 顶替 |
| 目标越远偏得越多（线性偏差） | `servoRadPerPos` 量值或 `encoderRadPerYaw` 未标定 | 重做第 1 步的比例标定，用"期望 yaw vs 实测 yaw"在多点校验 |
| `Yaw encoder (deg)` 停在某个值不动 / 跳动剧烈 | 编码器线松、`AnalogInput` 端口错、电压标定与实际不符（`encVoltMin/Max`）、EMA `encoderAlpha` 过大 | 先看编码器电压：覆盖不到 `[min, max]` 就重标电压；线束优先 |
| 编码器读数在行程内出现"跳变/环绕"（两个位置读到同一角） | `|encoderRadPerYaw · bigYawRange| > π`（小球侧 `smallYawRange`），单圈内多解 | 减小传动比（换齿轮比/加传动）或降低 `bigYawRange` / `smallYawRange`，不要靠改零位掩盖 |
| `Yaw on target` 永远为假 / 永不自动发射 | 编码器读数卡死；`onTargetToleranceRad` 过小；`onTargetFrames` 过大；手上没松刹车/舵机被顶住 | 看 `Yaw error (deg)` 是否恒定不收敛；先手动给一个 ±10° 目标验证闭环跟随 |
| 上电瞬间炮台猛转 | 手动首帧没用实测角初始化（`getMeasuredYaw()` 被绕过）；或编码器零位/比例错得离谱 | 检查是否绕开 `Turret.updateManual` 直接给绝对目标；重做零位 |
| 两侧遥测互相覆盖 / 只能看到一侧 | 直接调了 `YawController.setTelemetry()` 却仍用旧的无前缀键名，或自定义遥测里手写了同名键 | 统一用 `turretBig/turretSmall.setTelemetry()`；自定义键必须带侧前缀 |
| 某一侧舵机停止响应、另一侧正常 | 该实例被 `stop()` 后没有再 `update`（`stop()` **不写舵机**，也不会自动恢复） | 每帧调用 `update` / `updateStow`；需要回正时先 `update(0)` 再 `stop()` |
| 按住 A 但扳机不动 | `isReady()` 恒假：`targetSpeed == 0`（模型未标定或 `speedMax` 为 0）；飞轮 `isSettled()` 不成立；`pitchSettleTime` 被逐帧重置 | 先看遥测 `Auto ... speed`；检查 6 个模型是否都已标定；调 `speedDeadband` / 飞轮参数 |
| 扳机一开一合、球被卡住 | `fireHoldTime` 小于舵机行程；俯仰目标量化步长太小导致逐帧跳变 | 加大 `fireHoldTime`（≥ 舵机动作时间）、`pitchQuantStep` |
| 近/远距离总是差一点 | `RelPosBig/Small` 未标定；M1/M2/M4/M5 系数或 M3/M6 标定点未回归 | 做第 3、4 步 |
| 电池电压低时飞轮不到位 | 电压归一化限幅 `vScaleMin` 太严或 `kff` 偏小 | 查 `telemetryDetailed` 的 duty 分解，必要时放宽 `vScaleMin` |
| 自动/手动切换瞬间炮台猛转 | 手动状态未重新初始化（代码已处理：`manualInitialized = false`） | 若仍出现，检查是否绕过 `Turret` 直接调 `YawController` |
| ABS 模式转动车体后炮台不保持场地朝向 / 转回车体后指向偏了 | `clampManualAngle` 曾把被维持量回写为**钳制后**的输出，越限一次就永久改写锁定方向（已改为只回写 2π 折算） | 若仍复现：先看 `Big Manual angle (deg)` 在车体转动时是否**恒定**——不恒定则是 `encoderRadPerYaw` 符号/量值或 `pose.heading` 有问题 |
| 车一动、或一原地旋转，按住 A 就不打 | `speedDeadband` 与 `isSettled()` 耦合：射程逐帧变化 → 目标转速不断刷新 → 稳态计数永远清零（§4.3） | 属当前实现的行为边界，只能**停车发射**；不要靠加大 `speedDeadband` 硬顶（会牺牲出球一致性） |
| 电池电压正常、机构也在转，但永不自动发射 | 任一连续模型未标定（`pitchCot/speedModel/pitchInterp`）→ 解算速度 0 → `targetSpeed == 0` → `isReady()` 恒假 | 按 §9 填齐 6 个模型，或先用强制释放验证机构 |

---

## 13. 已知问题与历史记录

本节记录**代码事实**与**跨文件不一致**，供后续修改时对照。本文其余各节一律按"现在的代码"描述，不按"应该是什么"描述。

### 13.1 当前已知问题

| # | 现象 | 位置 | 影响 |
| --- | --- | --- | --- |
| 1 | 球门选择曾有两套相反规则：`RobotPosition` 的 `MIDDLE` 取上次抬升侧的**相反侧**，`AutoAimAction` 的 `MIDDLE` **保持上次锁定侧** | `RobotPosition.java`、`AutoAimAction.java` | **已修**：`RobotPosition` 统一为"抬升侧=同侧，`MIDDLE`/无读数保持上次选择（含 GP2.LT/RT 手动输入），本帧非 MIDDLE 观测优先"。`AutoAimAction` 仍是独立实现，待办：改为直接读 `RobotPosition.getGoalPose()` |
| 2 | `AutoAimAction` 的超时与成功都 `return false`，只有遥测 `AutoAim=Timeout` 能区分 | `AutoAimAction.java` | 用 `SequentialAction` / `ActionRunner` 无法做"对齐成功才允许发射"的门控 |
| 3 | `Vector2D.normalizeAngle` 用 while 循环逐次 ±2π，末尾还有一次 `fromPolar(...).getRadian()` 冗余往返 | `Vector2D.java` | 当前所有调用点输入有界，暂不触发；若把未限幅的积分量传进来，极小概率长时间空转 |
| 4 | TeleOp 球门有三条入口：MT1 非 MIDDLE 观测、GP2.LT/RT 手动设置、GP1.LT/RT 车头独立选门 | `RobotPosition.java`、`TeleOpMainBase.java` | 前两者写入同一个共享球门（MT1 本帧观测优先，否则保持含手动输入）；GP1 只在按住扳机时改车头目标、不写回共享球门，故车头/炮口可暂时指向不同门（有意设计） |
| 5 | 待实机回填 | `YawController`（`big/smallServoZeroPos`、`*ServoRadPerPos`、`*EncoderZeroRad`、`*EncoderRadPerYaw`、`*EncoderDir`、`*ServoMin/MaxPos`） | 默认值均为占位（0.5 / π / 0 / 1.0 / 1.0 / 0~1），未回填时自动瞄准的平转指向不可信（到位判据仍可能自洽，属"看起来在动但打不准"） |

### 13.2 历史变更记录

> 以下为历史保留，其中涉及的旧机制（单平转电机、编码器 tick、位置环、共享平转角、固定内收差角、双束几何判据、旧标定程序等）**均已在 2026-12 双舵机改造中删除**，不再出现在当前代码里。

**2026-11 瞄准代码重构（行为不变）**

- §3.1 公式位置改指 `utility/AimGeometry`；§4.4 解释器由内联字段改为 `TriggerGate`（并补分支顺序表）；§4.5 遥测来源改为每实例一个 `gate`；全篇行号锚点随重构更新。
- `TurretGuide.md`：§3 补「球门来源」与 `MIDDLE` 规则；§3.4 补档位表排序契约；§4.3 补「行驶中无法进入 ready」的行为边界；§7 重写位置环语义；§8 / §11 补参数与遥测语义；§12 增补排查项。
- `TurretPrompt.md`：`Shooter` 由位置环改为 `FlywheelCalculator`，补 `solve` / `setTrigger` / `getMinPitch` / `getMaxPitch` 与完整 `Params` 字段；补 `updateManual` 的语义。
- `AutoAimPrompt.md`：补 `speedDeadband`、`pitchQuantStep` 的必要性、模型未标定的后果、α↔pos 插值表顺序契约。
- `TurretTestPrompt.md`：`TurretManualTest` 的仰角改为 Dashboard 设置（与代码一致），补 右 trigger = intake。

**2026-11 缺陷修复（P0/P1/P2）**

| 级别 | 问题 | 修复 |
| --- | --- | --- |
| P0 | 触发保持窗口只比时间、不校验指向，球门切换或底盘转动时可带着约 18° 偏角连续出球 | 保持分支追加 `yawHoldOk = autoYawFeasible && yawReady` |
| P0 | 车头按固定 Up/Down 门转向、炮台按 HIVE 动态门瞄准，两者可指向相反球门 | 车头改为 **GP1.LT/RT 直接选门**（颜色映射与 GP2 一致），只影响车头、不写回共享球门 |
| P1 | `RobotPosition` 的 `MIDDLE` 取"上次抬升侧的相反侧"，一帧 MIDDLE 就翻转球门 | `MIDDLE` 改为保持上次选择（滞回），从未观测到抬升侧时默认 AudienceUp |
| P1 | 两发射器方位接近 180° 时共享平分线退化（`atan2(0,0)=0`），却仍判可行并自动发射 | 当时新增夹角上限判据（默认 90°）把退化转入"平转不可行"安全通路；**双舵机改造后该问题由单侧退化分支取代** |
| P1 | 手动 `GOAL` 模式用同一平分公式但缺退化判定，退化时会把球门方位当成车头方向 | 退化时保持上一帧有效方位，从未有效则**锁存**当前平转目标为基准（不得每帧回读 `getTargetYaw()`） |
| P1 | 退出自动瞄准时未清自动发射状态，`isFiring()` 可残留 `true` | 新增 `clearAutoFireState()` 类逻辑，`update(...)` 与 `updateManual(...)` 开头统一清自动发射状态（现由 `TriggerGate.clear()` 承担） |
| P1 | 射程越出转速模型标定区间后仍按旧公式线性外推，转速偏大/偏小、甚至顶到 `speedMax`，`isSettled()` 永不成立 | `solveAtRange` 把射程钳回模型 `[minRange, maxRange]`：区间外取边界值、不外推 |
| P1 | 预载在 `sol.speed > preSpeedMax` 时把仰角改成最高档，按 A 瞬间俯仰目标跳变、每次发射多等 `pitchSettleTime` | 预载只钳制**转速** `min(sol.speed, preSpeedMax)`，仰角一律用解算档位 |
| P2 | 自动瞄准的 yaw 目标逐帧由位姿重算，平转环把定位噪声放大成逐帧抖动 | 旧位置环新增目标死区；**现由 `YawController.targetDeadbandRad` 承担同一职责**（目标不变则不下发新舵机位置） |

**2026-12 双球远距离瞄准（已删除）**

当时为单平转电机结构引入"固定内收差角 + 双束几何可行性判定 + 单球偏移反推"，并新增相应遥测（夹角、两炮口实际方向）。这三项都是**单电机共享平转**的补偿手段，2026-12 双舵机改造后整体删除，`AimGeometry` 中的双束判据仅作历史保留、不再被调用。

**2026-12 炮台平转改双舵机 + 双绝对编码器（本次改造）**

| 类型 | 变更 | 实现 | 涉及文件 |
| --- | --- | --- | --- |
| 结构 | 大球/小球各持**独立平转舵机 + 独立绝对编码器**，`Turret` 变为**单炮台类**，调用方统一持 `turretBig` / `turretSmall` 两实例 | `Turret(HardwareMap, Telemetry, Side)`；`public final yawController` / `public final shooter` | `Turret.java`、`TeleOpMainBase.java`、各 Auto Action / OpMode |
| 重写 | 平转执行器改为**舵机位置直写 + 绝对编码器判到位**，删除位置闭环（PID/前馈）、编码器 tick、跨缝折返抑制 | 目标↔位置换算、实测角换算、到位消抖 | `YawController.java` |
| 重写 | 自动瞄准改为**每侧独立平分线**（`bisectorToGoalYaw`），射程沿本侧射线到 `x = goal.x` 求交；删除内收差角、共享平转角、双束可行性判定及其遥测 | `AimGeometry.bisectorToGoalYaw` / `rangeAlongRayToX` | `Turret.java`、`AimGeometry.java` |
| 变更 | `AimMode { BIG, SMALL, BOTH }` 移入 `TeleOpMainBase`，**只决定哪一侧允许发射**；按键改为 GP2 十字键 ←/→/↑ | `allowedBig = mode != SMALL`、`allowedSmall = mode != BIG` | `TeleOpMainBase.java` |
| 变更 | 自动阶段不再强制小球模式，改由 Action 显式给大球 `allowFire=false`、小球 `allowFire=触发使能` | `turretBig.update(false, preload, false)` / `turretSmall.update(allowFire && triggerEnabled, preload, false)` | `AutoAimAction.java`、`AutoTurretAimShootWithChassisAction.java`（两套程序族各一份） |
| 变更 | `Turret` API 收敛为 4 参直接目标 `update`、`updateStow`、3 参自动 `update`、`updateAutoAssist`、4 参 `updateManual`；每实例一个 `TriggerGate`、可各自 `setFireHoldTimeOverride` | 单侧目标分配顺序：强制释放 > 平转不可行 > 允许发射（含 trim）> 预载 | `Turret.java`、`TriggerGate.java` |
| 新增 | 平转标定台 `TurretPanCalibration`（`bigTestPos` / `smallTestPos` / `stickGain`），三步标定零位、比例与方向、限位 | 直接驱动两个舵机、读回两个编码器 | `OpModes/TurretPanCalibration.java` |
| 删除 | 三套旧平转电机标定/整定程序 | 已由 `TurretPanCalibration` 取代 | `OpModes/` |
| 遥测 | 键名改为带侧前缀：`Big/Small Yaw …`、`Big AutoYaw …`、`Big Manual …`；新增 `Auto fire side`、`Auto allow fire big / small` | `YawController.setTelemetry`、`Turret.setTelemetry`、`TeleOpMainBase` | 三个文件 |
| 文档 | 本文件全篇按双舵机事实重写（§1、§3、§4、§7、§9、§10、§11、§12） | — | `TurretGuide.md` |

> 单人操作模式（GP1 一人操控全部）在本次改造前的版本中存在，现已在 `TeleOpMainBase` 中移除；当前只有双人按键映射（§10.1 / §10.2）。

> 未处理（本次范围外）：`AutoAimAction` 的首帧微分冲击与"成功/超时都返回 false"（自动阶段）；§12 表中"行驶中打不了"的行为边界。
