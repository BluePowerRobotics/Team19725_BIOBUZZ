# 自动瞄准计算流程与标定参数

> 本文描述当前代码（`Turret` / `Shooter` / `YawController` / `AimGeometry`）的自动瞄准完整链路。
> 坐标系：场地系 x 为车体 0 rad 时的前进方向、y 为车体左侧；车体系 x 车头、y 车体左侧；
> heading / yaw 逆时针为正，单位 rad（文中另注明 deg 的除外）。
> 长度单位：英寸 (in)。

---

## 1. 总览

```
RobotPosition (融合位姿 pose + 球门点 goal)
        │
        ▼
Turret.update(allowFire, preload, forceReleaseBig, forceReleaseSmall)
        │
        ├─ 有效性闸门：pose/goal 有限？
        ├─ 逐模式解算 AimMode = BIG / SMALL / BOTH
        │     ├─ 发射器地面位置 p_s = p + R(θ)·RelPos
        │     ├─ 平转角 yaw = wrap(atan2(Δy, Δx) − θ)
        │     ├─ 射程 R（沿瞄准射线到球门前沿；平分线退化时回退点距）
        │     └─ Shooter.solveAtRange(yaw, R) → {yaw, range, pitchPos, speed, rangeValid}
        ├─ YawController.update(autoYawTarget) → yawReady / onTarget
        ├─ 目标分配 resolveTarget：forceRelease > 平转不可行 > (allowFire && rangeValid) > 预载
        ├─ Shooter.updateMechanisms(speed, pitch) → bigReady / smallReady
        └─ TriggerGate.update(...) → 实际扳机 + 下降沿清球道计数
```

代码入口：

- 自动瞄准：[Turret.update(boolean allowFire, boolean preload, boolean forceReleaseBig, boolean forceReleaseSmall)](Turret.java)
- 手动/开放环：[Turret.update(double yaw, double pitchBig, double pitchSmall, int speedBig, int speedSmall, boolean triggerBig, boolean triggerSmall)](Turret.java)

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
Turret.RelPosBig   = (-2.362, -4.173);  // 大球，y<0 = 车体右侧
Turret.RelPosSmall = (-2.362,  4.567);  // 小球，y>0 = 车体左侧
```

地面投影：`p_s = p + R(θ)·rel`，`R(θ)` 为按 heading 的二维旋转。

### 2.3 瞄准模式

`Turret.AimMode`（默认 `BOTH`，`cycleAimMode()` 轮换；`setAimMode()` 直接设定）：

- `BIG`：平转对准“大球 → 球门两端点连线”的角平分线，射程沿平分线到球门前沿；小球只预载、扳机恒关；
- `SMALL`：平转对准“小球 → 球门两端点连线”的角平分线，射程沿平分线到球门前沿；大球只预载、扳机恒关；
- `BOTH`：两炮台分别对准球门左右端点，平转取劣角平分线；射程按“炮台实际指向到球门前沿”计算。

> **自动程序锁定 SMALL 模式**：`AutoAimAction` 与 `AutoTurretAimShootWithChassisAction`（`AutoFullFeatured` / `AutoConservative` 两套）在进入自动发射阶段时，会先保存当前 aimMode，再强制 `setAimMode(AimMode.SMALL)`，结束（发射完成或超时）时恢复。因此自动阶段**全程只用小炮台瞄准与发射**，大炮台无预载扳机恒关，射表按小炮台位置 `shooterPosSmall` 解算。手动阶段（TeleOp）不受影响，aimMode 维持默认 `BOTH` 或操作手 `cycleAimMode()` 选定的值。

---

## 3. 逐模式解算

### 3.1 通用方位与距离（`AimGeometry`）

$$
\beta=\operatorname{atan2}(y_g-y_s,\;x_g-x_s),\qquad
\psi=\operatorname{wrap}(\beta-\theta)\in(-\pi,\pi]
$$

- 点射程：$R=\lVert p_g-p_s\rVert_2$（`rangeTo`）。
- 沿射线到球门前沿：射线方向 `φ = θ + ψ`，
$$
t=\frac{x_{goal}-x_s}{\cos\phi}
$$

`t ≤ 0`（射线背向球门）或 `|cos φ| ≤ 1e-6`（近乎平行）时返回 NaN（`rangeAlongRayToX`）。

### 3.2 BIG / SMALL 模式

1. 端点：`E± = (gx, gy ± 10)`；
2. 对每个发射器分别求它到 `E+`、`E−` 的车体方位角，取**劣角平分线**作为该发射器的平转角
   （`AimGeometry.bisectorYaw`；夹角超过 `maxShooterYawSpread` 或退化时回退为对准球门点的点解算）；
3. 射程沿该平分线的场地朝向与球门前沿 `x = gx` 求交（`rangeAlongRayToX`，与 BOTH 同公式）；
4. `bigSol / smallSol` 都算（另一侧供预载），`autoYawTarget = (BIG ? bigSol.yaw : smallSol.yaw)`，
   `autoYawFeasible = |autoYawTarget| ≤ YawController.yawRange`。

### 3.3 BOTH（共同）模式

1. 端点：`endUp = (gx, gy + 10)`，`endDown = (gx, gy − 10)`；
2. 观察点取两发射器安装点中点 `center`，分别求 `yawUp / yawDown`；
3. **动态左右分配**：`wrap(yawUp − yawDown) > 0` → 上方端点为“左”；
   左端点给小球、右端点给大球，得到 `yawSmall / yawBig`；
4. **并拢检测**：若 `wrap(yawSmall − yawBig) < 0`（两连线向内交叉，无法同时命中），
   本帧 effective 回退为 `SMALL`：改用端点半分线解算（与 SMALL 模式完全一致），平转取 `smallSol.yaw`；
5. 否则：
   - 平分线 \(\psi_{bis}=\operatorname{atan2}(\sin\psi_1+\sin\psi_2,\ \cos\psi_1+\cos\psi_2)\)，
     仅当 `|wrap(ψ1 − ψ2)| ≤ maxShooterYawSpread` 时可用；
   - 射程按 `rangeAlongRayToX(..., gx)` 分别求大/小发射器的沿射线距离；
   - `autoYawFeasible = |ψ_bis| ≤ yawRange`；
6. 若平分线为 NaN 或任一射程为 NaN（退化/背向/平行）：`autoYawFeasible = false`，
   保持上一帧解算 `autoBigSolution / autoSmallSolution`，首帧无历史则用点解算兜底。

### 3.4 无有效定位

`pose` 或 `goal` 非有限时：

- 清空解算结果、`autoYawFeasible = false`、清空两个 TriggerGate；
- 平转保持上一目标，两个发射器 `speed=0, pitch=getMaxPitch()`（安全姿态）；
- 返回 `FireReady(false, false)`。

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
| 大球 M3 | 0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0 | 76, 72.8, 70.65, 67.35, 63.6, 59.7, 56.0, 53.5, 50.9, 49.5, 49.2 |
| 小球 M6 | 0, 0.1, 0.2, 0.3, 0.4, 0.5 | 61.5, 59.8, 57.5, 53.8, 50.4, 47.65 |

> 两张表都是“pos 越大，物理仰角越小”。
>
> **六个模型均已标定**：
>
> - 大球：`cot α = 0.0115356·R + 0.0807449`，`s² = 152.6·R² + 2036617.3`；
> - 小球：`cot α = 0.0113636·R + 0.183288`，`s² = 336·R² + 1320752.7`。
>
> 有效射程区间：大球 `[15, 65] in`、小球 `[32, 63] in`；区间外取端点、不外推。

---

## 4. 平转闭环（`YawController`）

每帧 `update(autoYawTarget)`：

1. **钳制**：`yaw ∈ [−yawRange, +yawRange]`（`yawRange = π/2`）；
2. **折返抑制**：目标跨 ±range 两端且最短角差 ≤ `yawSeamHysteresis` 时保持上一目标，
   避免正后方附近整圈反转；抑制残差计入到位判据；
3. **目标死区**：请求 tick 与已下发 tick 差 < `targetDeadbandTicks` 时不重下 setpoint；
4. **tick 映射**：`targetTicks = yawZeroTicks + yawUsage·tickPerRad`；
5. **PIDSVA 位置闭环**：`power = PIDSVA.calculate(targetTicks, currentTicks, dt)`；
6. **到位判据** `onTarget`：位置误差 ≤ `onTargetTolerance`（0.02 rad）、
   角速度 ≤ `onTargetRateTolerance`（0.15 rad/s）、连续满足 `onTargetFrames`（3）帧。

---

## 5. 目标分配、就绪与扳机

### 5.1 每发射器目标分配（`resolveTarget`，顺序不可调）

1. **强制释放**（`forceReleaseX`，仅允许侧）→ 直接用解算 `{speed, pitch}`，扳机强制开；
2. **平转不可行**（`autoYawFeasible=false`）→ 保持上一帧 `getTargetSpeed()/getTargetPitch()`；
3. **允许发射且射程有效**（`allowFire=true && sol.rangeValid`）→ 用解算 `{speed, pitch}`；
   射程超出 `[minRange, maxRange]` 的一侧**只预载、不发射**；
4. **预载**（`preloadFor`，**开关只控制飞轮转速，平转与仰角始终预载**）：
   - 近端（`sol.range < minRange` 或车身中心在 `NoShootArea` 内）→
     `pitch/speed` 取 `minRange` 处解算值，`speed = preload ? min(near.speed, preSpeedMax) : 0`；
   - 远端（`sol.range > maxRange`）→ `pitch` 取 `maxRange` 处解算值（该发射器最远的最高舵机位），
     `speed = preload ? preSpeedMax : 0`；
   - 区间内 → `pitch=sol.pitch`；`speed = preload ? min(sol.speed, preSpeedMax) : 0`。

被模式屏蔽的一侧始终走预载分支，扳机恒关（含强制释放）。

### 5.2 机构就绪（`Shooter.isReady`）

- 飞轮：`targetSpeed > 0` 且 `FlywheelCalculator.isSettled()`（误差在 `settleFrac` 带内、
  连续 `settleFrames` 帧）；
- 俯仰：目标变更后经过 `pitchSettleTime`（0.25 s，舵机无位置反馈，用时间近似）；
- 转速死区：新目标与当前目标差 < `speedDeadband` 时不刷新目标（避免逐帧清零稳态计数）。

### 5.3 自动扳机（`TriggerGate`）

每侧独立，判定顺序：

1. 强制释放 → 开；
2. 不允许发射或平转不可行 → 关，清保持窗口；
3. `canFire = feasible && yawReady && ready && allowed && rangeValid` → 开，
   并保持到 `now + fireHoldTime`（0.15 s）；
4. 否则 → 仅在“指向仍有效（`yawHoldOk`）且仍在保持窗口内”时继续开，否则关。

任何 `true → false` 下降沿 → `resetBallCount()` 清空球道计数。
**注意：保持窗口只吸收“转速/俯仰就绪”的逐帧抖动，不吸收指向失效。**

---

## 6. 需要标定的全部参数

### 6.1 场地球门与几何（`HypParams` / `Turret`）

| 参数 | 当前值 | 说明 |
|---|---|---|
| `Red/BlueAudienceUp/Down` | (±19.5, ±12.75) | 球门中心点；换场地/换赛季必须重测 |
| `GoalHalfWidthIn` | 10.0 | 球门半宽（开口宽 20 in） |
| `Turret.RelPosBig` | (−2.362, −4.173) | 大球旋转中心车体坐标；用卷尺/图纸测 |
| `Turret.RelPosSmall` | (−2.362, 4.567) | 小球旋转中心车体坐标 |
| `HypParams.NoShootArea` | 矩形 x∈[−24,24]、y∈[−72,72] | 不可发射区凸多边形；设 null 关闭 |
| `Turret.fireHoldTime` | 0.15 s | 自动发射最短保持；按舵机动作时间调 |
| `Turret.maxShooterYawSpread` | π/2 | 两炮台方位角允许最大夹角；超限判不可行 |

### 6.2 平转（`YawController`）

| 参数 | 当前值 | 说明 |
|---|---|---|
| `tickPerRad` | −537.9 | 编码器 tick 与 yaw 的映射（含符号）；1/4 圈 = −845 tick，转已知角度实测 |
| `yawZeroTicks` | 0.0 | 机械 yaw=0 时的编码器读数（就地零位标定可改） |
| `motorReversed` | false | 方向开关，保证“正功率 → tick 增加”；接线反了必须开 |
| `yawRange` | π/2 | 机械硬限位 ±90° |
| `kP / kI / kD` | 0.005 / 0 / 0 | 位置环增益（tick 误差 → 功率） |
| `kS / kV / kA` | 0.05 / 2e-4 / 0 | SVA 前馈（静摩擦 / 速度 / 加速度） |
| `maxI / iZone` | 1.0 / 200 | 积分限幅与分离阈值 |
| `outputMin / outputMax` | −1 / 1 | 输出限幅 |
| `onTargetTolerance` | 0.02 rad | 到位位置容差（≈1.15°） |
| `onTargetRateTolerance` | 0.15 rad/s | 到位角速度容差 |
| `onTargetFrames` | 3 | 到位去抖帧数 |
| `targetDeadbandTicks` | 2.0 | 目标死区，抑制逐帧抖动 |
| `yawSeamHysteresis` | 0.1 rad | ±range 跨缝折返抑制窗口 |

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
| `motorReversed` | true / true | 飞轮方向（装配相关） |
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

1. **机械零位**：`YawController.yawZeroTicks` 就地零位（或 `TurretTickTest` 测 `tickPerRad`）；
2. **俯仰表 M3 / M6**：用 `PitchInterpCalibration` 逐点记录“舵机位置 → 实测仰角”；
3. **采样本**：`AimModelCalibrationTuner` 在不同射程/仰角/转速下打点，导出 CSV；
4. **回归**：程序外拟合 `cot α = a·R + b` 与 `speed² = k·R² + n`（自变量取 `R²`、因变量取 `speed²`），分别填 6.4 / 6.5；
5. **验证**：现场开“自动参数”对比解算与实际弹道，必要时调 `preSpeedMax`、
   `pitchQuantStep`、`speedDeadband`、`fireHoldTime`。

---

## 8. 注意事项

- **单位**：模型内部仰角为 rad；插值表输入/输出为 deg；下发舵机为位置 [0,1]。
  换算链：`α(rad) → α(deg) → posForAlphaDeg → pos`，不要混用。
- **BOTH 的左/右是动态的**：由机器人视角逐帧分配，不是场地固定左右。
- **射程区间外只预载**：`clampRange` 取端点、不外推；超出大球 `[15, 65]`、小球 `[32, 63]` 的一侧
  不会自动发射（`rangeValid=false`），只按第 5.1 节的近端/远端规则预载。
  强制释放（`forceReleaseX`）仍可越过该限制。
- **`getMaxPitch()/getMinPitch()` 是舵机位置极值**，不是物理最高/最低仰角；
  当前表为“pos 大 → 仰角小”，使用安全姿态时需按实际表方向理解。
- **BOTH 并拢**（`wrap(yawSmall − yawBig) < 0`）时本帧按 SMALL 执行，不改变操作手选择。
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