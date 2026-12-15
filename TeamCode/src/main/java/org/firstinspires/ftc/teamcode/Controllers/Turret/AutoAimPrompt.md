修改Turret, 实现自动瞄准功能：

## 1. 入口与前提

`Turret` 是单侧炮台类，机器人上同时存在 `turretBig`（`Side.BIG`）与 `turretSmall`（`Side.SMALL`）。
自动瞄准入口为每侧各调一次的 `boolean update(boolean allowFire, boolean preload, boolean forceRelease)`：
自动计算本侧目标参数（平转角度、俯仰角度、发射器速度），通过 `yawController.update(yaw)` 下发平转，
`shooter.updateMechanisms(speed, pitch)` 下发机构，扳机由 `TriggerGate` 独立决策。
返回"本侧当前是否具备发射条件"（平转到位 + 机构就绪 + 射程有效）。

另有 `updateAutoAssist()`：手动模式按住 GP2.Y 时调用，内部等价于
`updateAuto(allowFire=true, preload=true, forceRelease=false, triggerInhibit=true)`，
即按发射解算值下发平转/俯仰/转速（不按 `preSpeedMax` 钳制），但扳机恒关。

当前车辆和球门位置从 `RobotPosition` 获取：位姿用 `getPose2d()`，球门用 `getGoalPose()`。
球门优先级：本帧 MT1 非 MIDDLE 观测 > TeleOp 中 GP2.LT/RT 手动设置 > 上一帧保持。

## 2. 平转角：每侧独立平分线

两侧平转**完全独立**（各 1 个舵机 + 1 个绝对编码器），没有共享平转角、没有内收差角、没有共同瞄准模式。

对每一侧（本侧炮台地面位置 `p_s = p + R(θ)·rel`，`rel` 取 `RelPosBig` / `RelPosSmall`）：

1. 球门两端点：`E± = (goal.x, goal.y ± GoalHalfWidthIn)`，`GoalHalfWidthIn = 10.0`（开口宽 20 in）；
2. 单位向量 `u± = normalize(E± − p_s)`（`|E± − p_s| ≤ 1e-9` → 返回 NaN）；
3. `w = u+ + u−`；若 `|w| > 1e-4`，场地朝向 `fieldYaw = atan2(w.y, w.x)`；
4. **180° 退化分支**（两端方向相反）：取球门线段法向 `n = (1, 0)`，若
   `dot(n, FIELD_CENTER − p_s) < 0` 则取 `−n`（`FIELD_CENTER = (0,0)`），`fieldYaw = atan2(n.y, n.x)`；
5. 车体相对目标角 `targetYaw = normalize(fieldYaw − pose.heading)`。

实现为 `AimGeometry.bisectorToGoalYaw(pose, turretPos, goal, GoalHalfWidthIn, FIELD_CENTER)`。

**射程**：沿场地朝向 `heading + targetYaw` 与球门前沿直线 `x = goal.x` 求交
（`AimGeometry.rangeAlongRayToX`），`d = (goal.x − p_s.x)/cos φ`（例：垂直距离 20 in、与法线夹角 60°
→ 40 in）。非有限或 `d ≤ 0`（射线背向球门面）或近乎平行（`|cos φ| ≤ 1e-6`）→ 判平转不可行。

**平转可行性**：`autoYawFeasible = |targetYaw| ≤ yawController.getYawRange()`（本侧 `bigYawRange` / `smallYawRange`，取绝对值，默认 π/2 即 ±90°）。
不可行时保持上一帧解算（`autoYawTarget` 取 `yawController.getTargetYaw()`，不再下发新目标）、
`autoYawFeasible = false`、本帧不发射；首帧无历史时用点解算 `shooter.solve(...)` 兜底，同样不发射。
底盘瞄准模式（`setChassisAimMode(true)`）下平转目标强制为 0、`autoYawFeasible = true`，且此时射程沿车头方向（`pose.heading`）计算。

## 3. 单侧目标分配（`resolveTarget`，顺序不可调）

分支只依赖本侧状态：

1. **强制释放**（`forceRelease`，上层已按 `AimMode` 折算）→ 直接采用解算 `{speed, pitch}`，扳机强制开；
2. **平转不可行**（`autoYawFeasible == false`）→ 保持上一帧 `getTargetSpeed()/getTargetPitch()`，
   本帧不自动释放扳机；
3. **允许发射且射程有效**（`allowFire && sol.rangeValid`）→ 采用解算 `{speed, pitch}`，转速附加
   `HypParams.autoFireSpeedTrim`（钳到 ±150 tick/s，仅此路径生效）；
4. **否则 → 预载**。

预载算法（`preloadFor`，**`preload` 开关只控制飞轮转速，俯仰始终按解算结果**）：
位于不可发射区（已知凸多边形，判据用车辆中心 `pose.position`）或射程小于该发射器有效下限
`minRange` 时，预载速度与仰角取 `minRange` 处的解算值；射程大于 `maxRange` 时，预载速度取
`preSpeedMax`、仰角取 `maxRange` 处的解算值；其余情况转速取 `min(解算速度, preSpeedMax)`、
仰角保持解算值。`preload = false` 时上述转速一律为 0（仰角不变）。
射程超出 `[minRange, maxRange]` 的一侧不自动发射，仅保持预载（强制释放除外）。

当解算转速超过 `speedMax` 时按 `speedMax` 钳制。

## 4. 瞄准允许侧：`AimMode` 已迁移到 `TeleOpMainBase`

`AimMode {BIG, SMALL, BOTH}` 现在是 `TeleOpMainBase` 的内部枚举（默认 `BOTH`），**只决定哪一侧允许发射**：

```java
allowedBig   = aimMode != AimMode.SMALL;
allowedSmall = aimMode != AimMode.BIG;
```

- 自动瞄准下按键（边沿触发）：GP2 `dpad_left → SMALL`、`dpad_right → BIG`、`dpad_up → BOTH`；
- 两侧仍各自按自己的平分线瞄准、各自预载，被屏蔽的一侧只是扳机恒关（连 GP2.RB 强制释放也不释放）。

**自动阶段不再强制 SMALL**：`AutoAimAction` / `AutoTurretAimShootWithChassisAction` 直接给两侧传不同的
`allowFire`——大球传 `false`（只预载，不扣扳机），小球传"触发使能"；`ready` 取小球那一路，
`firing = turretSmall.isFiring()`。

## 5. TriggerGate 与 fireHoldTime

每侧一个独立 `TriggerGate`，调用签名为
`update(forceRelease, allowFire, yawFeasible, canFire, yawHoldOk, nowSec, holdSec)`，其中

```text
forceRelease = 扳机未抑制 && forceRelease
allowFire    = 扳机未抑制 && allowFire
yawFeasible  = autoYawFeasible
canFire      = autoYawFeasible && yawReady && mechReady && sol.rangeValid
yawHoldOk    = (autoYawFeasible && yawReady) && sol.rangeValid
holdSec      = fireHoldTimeOverride > 0 ? fireHoldTimeOverride : fireHoldTime
```

判定顺序：① 强制释放 → 开，清保持窗口；② 不允许发射或平转不可行 → 关，清保持窗口；
③ `canFire` → 开，并把保持窗口推到 `nowSec + holdSec`；④ 否则仅在 `yawHoldOk && nowSec < holdUntil`
时继续开。

自动释放后至少连续保持 `fireHoldTime`（默认 0.15 s）：飞轮稳态判据会在目标转速变化时清零，
自动瞄准下转速随射程逐帧重算，就绪状态可能在到位边界附近逐帧抖动，最短保持时间用于避免扳机舵机
逐帧开合、打断装填。保持窗口**只吸收"转速/俯仰就绪"的抖动，不吸收"指向失效"**：窗口内仍要求
`yawHoldOk`，否则球门切换或底盘转动时会被连续开到窗口结束。取消允许发射、平转超限或指向失效、
强制释放松手时立即关闭扳机。

`isFiring()` 返回 `gate.isFired()`，是上层送球联动与遥测的唯一真值来源；
`setFireHoldTimeOverride(sec)` 供自动 Action 把一次扳机拉长到 1.5 s 级别（`<= 0` 恢复全局值）。
任一 `true → false` 下降沿（`gate.justReleased()`）→ `resetBallCount()` 清空球道计数。

## 6. 解算模型与防抖

仰角是连续量：每颗球 3 个模型（大球 M1~M3 / 小球 M4~M6，互不共享）。射程先钳到标定区间
`[minRange, maxRange]`，然后 `cot α = cotSlope·R + cotIntercept` 得物理仰角，按 M3/M6 的 `(pos, α)`
标定点分段线性插值得到俯仰舵机位置（越界取端点），最后按 `pitchQuantStep` 量化；
飞轮转速由 `speed = sqrt(speedSlope·R² + speedIntercept)` 算出并按 `speedMax` 钳制。

射程逐帧重算还会同时冲击另外两个量，因此有两处防抖（缺了任何一处，`isReady()` 都会永远不成立）：

- 转速死区 `speedDeadband`（默认 20 tick/s）：新解算转速与当前目标之差小于该值时不刷新目标。
  位姿噪声让目标逐帧跳动，而 `FlywheelCalculator` 只要目标变化 1 tick/s 就清空稳态计数；
- 俯仰目标量化 `pitchQuantStep`（默认 0.005）：解算出的舵机位置按该步长取整，射程噪声不再让
  俯仰目标逐帧微跳、反复重置 `pitchSettleTime` 的计时起点。

任一连续模型未标定（`pitchCot` / `speedModel` / `pitchInterp` 非法：系数非有限、`minRange ≥ maxRange`、
插值表不足 2 点或未按 pos 升序）时，`solve()` 退化为「最高仰角 + 转速 0」，`isReady()` 因目标转速为 0
恒假 —— 表现为永不自动发射，这是模型未配置的典型症状，不是扳机或平转的问题。M3/M6 标定点必须按
`pitchPos` 升序、与实测仰角一一对应；标定顺序为先 `PitchInterpCalibration`，再 `AimModelCalibration`。

## 7. 平转到位判据（`YawController`）

舵机位置直写 + 绝对编码器判到位，**没有 PID / tick / 折返抑制 / 角速度判据**：
`targetYaw` 钳到本侧 ±`getYawRange()` → `targetDeadbandRad` 死区保持 → 每帧写一次舵机位置 →
每帧唯一一次 `encoder.update()` → 连续 `onTargetFrames`（3）帧 `|error| ≤ onTargetToleranceRad`
（0.03 rad）才判到位。`stop()` 只清状态、不写舵机；`updateStow()` 必须每帧调用以保持收纳姿态。
