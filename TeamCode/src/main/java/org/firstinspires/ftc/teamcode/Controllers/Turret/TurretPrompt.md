完成Turret包负责控制炮台，要求如下：

## 机械结构

炮台由**两个完全独立的平转机构**组成：大球发射器与小球发射器各有自己的平转舵机
（`yawBig` / `yawSmall`，`Servo`）和自己的绝对模拟编码器（`encoderBig` / `encoderSmall`，
`AnalogInput`），两侧平转角互不影响、各自瞄准。每个发射器另有：一个飞轮电机
（`shooterBig` / `shooterSmall`）、一个由舵机控制的仰角机构（`pitchBig` / `pitchSmall`，
文档里称"俯仰"）和一个由舵机控制的扳机（`triggerBig` / `triggerSmall`）。
旧的共享平转电机已删除，**不再存在"两侧朝向固定平行"的机械约束**。

## 各文件功能

### Turret.java：单个炮台（一侧）

`Turret` 是**单侧炮台控制器**，一台机器人持有两个实例：

```java
turretBig   = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
```

构造参数：`hardwareMap`、`telemetry`、`Side`（`BIG` / `SMALL`，决定器件名、机构参数、相对位置 `relPos`
与遥测前缀 `Big` / `Small`）。每个实例持有：

- `public final YawController yawController`：本侧平转执行器（1 舵机 + 1 绝对编码器）；
- `public final Shooter shooter`（另有 `getShooter()`）：本侧发射器。

提供 5 个入口，语义不同，**不要混用**，均每帧调用一次：

- `boolean update(double yaw, double pitch, int speed, boolean trigger)`：直接下发，`yaw` 为目标平转角
  （rad，0 = 车头，超限被钳制），`pitch` 为俯仰舵机位置，`speed` 为飞轮转速 (tick/s)，
  `trigger` = true 表示释放扳机；返回"平转到位且机构就绪"。
- `boolean updateStow()`：收纳姿态，等于 `update(0, params.pitchMax, 0, false)`；**必须每帧调用**
  （舵机靠位置指令保持，停止更新会停在最后指令处）。
- `boolean update(boolean allowFire, boolean preload, boolean forceRelease)`：自动瞄准，位姿与球门由
  `RobotPosition` 提供（`getPose2d()` / `getGoalPose()`，优先级：本帧 MT1 非 MIDDLE 观测 >
  TeleOp GP2.LT/RT 手动设置 > 上一帧保持），行为见 AutoAimPrompt.md。
- `boolean updateAutoAssist()`：自动参数辅助（手动模式按住 GP2.Y 时调用），按自动解算下发平转/俯仰/转速，
  转速取发射解算值（不按预载上限钳制），扳机恒关；返回本侧是否具备发射条件（仅作遥测参考）。
- `boolean updateManual(double yawRate, double pitch, int speed, boolean trigger)`：手动瞄准，
  `yawRate` 是**平转角速度**（rad/s，逆时针为正），由 `Turret` 积分成被维持的角度，再按
  `YawMode {RELATIVE, ABSOLUTE, GOAL}` 映射成车体相对 yaw。

其他公开接口：`isAutoAimReady()`、`isFiring()`（自动瞄准下本帧扳机是否释放）、
`setFireHoldTimeOverride(double)`、`setChassisAimMode(boolean)` / `isChassisAimMode()`（底盘瞄准模式：平转目标恒为 0，射程沿车头方向计算）、
`getManualYawMode()` / `setManualYawMode(...)` / `cycleManualYawMode()`、
`stop()`、`setTelemetry()`、`getSide()`、`getName()`、`getShooter()`。

超参数：

- `RelPosBig = (-2.362, -4.173)`：大球炮台旋转中心地面投影在相对坐标系中的坐标，单位 inch；
- `RelPosSmall = (-2.362, 4.567)`：小球炮台旋转中心地面投影在相对坐标系中的坐标，单位 inch；
- `FIELD_CENTER = (0, 0)`：场地中心，仅在平分线 180° 退化时用于选择指向半侧；
- `fireHoldTime = 0.15`：自动发射时扳机的最短连续释放时间（秒），吸收就绪状态的逐帧抖动；
  取消发射、平转超限、强制释放松手时立即关闭。

### YawController.java：单侧平转执行器

**舵机位置直写 + 绝对编码器判到位**，没有 PID / 前馈 / SlotConfig / tick 换算 / 折返抑制 / 角速度判据。

- `update(double targetRad)`：目标钳制到本侧 ±`getYawRange()` → `targetDeadbandRad` 死区保持 → 每帧写一次
  `servo.setPosition(pos)` → **每帧唯一一次** `encoder.update()` → 连续 `onTargetFrames` 帧
  `|error| ≤ onTargetToleranceRad` 才返回 true。
- `stop()`：只清到位状态与误差，**不写舵机**。
- 换算：
  - `pos = clamp(servoZeroPos + targetYaw / servoRadPerPos, servoMinPos, servoMaxPos)`；
  - `measuredYaw = normalize(encoderDir · (encAngle − encoderZeroRad) / encoderRadPerYaw)`；
  - `error = normalize(targetYaw − measuredYaw)`。

超参数（`@Config` 静态字段，大/小各一套；标称默认值均为占位值，必须用 `TurretPanCalibration` 实测回填）：

- `bigServoZeroPos` / `smallServoZeroPos` = 0.5：yaw = 0 时的舵机位置；
- `bigServoRadPerPos` / `smallServoRadPerPos` = π：每 1.0 舵机位置对应的炮台转角 (rad，含方向符号)；
- `bigServoMinPos/MaxPos`、`smallServoMinPos/MaxPos` = 0 / 1：舵机允许位置区间（机械限位保护）；
- `bigEncoderZeroRad` / `smallEncoderZeroRad` = 0：yaw = 0 时的编码器角度 (rad)；
- `bigEncoderRadPerYaw` / `smallEncoderRadPerYaw` = 1：传动比（编码器转角 / 炮台转角），
  约束 `|ratio · bigYawRange| ≤ π`（小球侧用 `smallYawRange`）（否则编码器单圈内多解）；
- `bigEncoderDir` / `smallEncoderDir` = 1：编码器方向（±1）；
- `bigEncVoltMin=0.014` / `bigEncVoltMax=3.239`、`smallEncVoltMin=0.013` / `smallEncVoltMax=3.236`：
  编码器全行程电压标定端点；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认；
- `encoderAlpha` = 0.8：`AnalogEncoder` 内置角度 EMA 系数；运行期修改即时生效，但会重建 `AnalogEncoder` 并重置 EMA 滤波，需重新读数确认；
- `bigYawRange` = π/2：大球侧平转目标钳制范围 (rad，取绝对值)；目标超出本侧范围时 `autoYawFeasible=false`，不发射；
- `smallYawRange` = π/2：小球侧平转目标钳制范围 (rad，取绝对值)；目标超出本侧范围时 `autoYawFeasible=false`，不发射；
- `targetDeadbandRad` = 0.005：目标死区，抑制位姿噪声引起的舵机高频微动；
- `onTargetToleranceRad` = 0.03：到位容差 (rad，≈1.7°)；
- `onTargetFrames` = 3：到位消抖帧数，用于判断是否允许发射。

遥测键（前缀 `Big ` / `Small `）：`Yaw target (deg)`、`Yaw current (deg)`、`Yaw error (deg)`、
`Yaw on target`、`Yaw servo pos`、`Yaw encoder (deg)`。

### Shooter.java：单个发射器

提供一个 update 函数，每帧调用设置目标速度、舵机位置和扳机状态，钳制到可用范围后，
**飞轮用 `utility/Shooter/FlywheelCalculator`（第 4 代控制律，已不再使用 PIDSVA）**做速度闭环，
俯仰与扳机舵机直接下发位置。

功能：

- `update(speed, pitch, release)`：下发目标并返回 `isReady()`（飞轮稳态 + 俯仰动作时间）；
- `updateMechanisms(speed, pitch)`：只更新飞轮与俯仰（自动瞄准路径用，扳机由 `TriggerGate` 单独写）；
- `setTrigger(release)`：只写扳机，不重算速度环；
- `solve(robotPose, goalPose, relPos)`：点解算，返回 `ShotSolution{yaw, range, pitch, speed, rangeValid}`；
- `solveAtRange(yaw, range)`：按给定平转角与该方向上的射程解算（自动瞄准主路径）；
- `getMaxPitch()`：插值标定表（M3/M6）的最高舵机位置（无效定位时的安全姿态）。

超参数（`Params`，大球 / 小球各一份实例：`BIG_PARAMS` / `SMALL_PARAMS`）：

- `flywheel`：`FlywheelParams`（飞轮速度环全部参数，`BIG` / `SMALL` 两个静态实例），见 `utility/Shooter/`；
- `pitchMin` / `pitchMax`：俯仰舵机可用位置范围；
- `pitchSettleTime`：俯仰目标变更后视为到位的近似时间（秒）；
- 自动瞄准共 6 个模型，大球 M1~M3 / 小球 M4~M6，参数与标定表完全分开：
  - `pitchCot`（M1/M4）：`cot α = cotSlope·R + cotIntercept`，含 `minRange` / `maxRange`；
  - `speedModel`（M2/M5）：`speed² = speedSlope·R² + speedIntercept`（`speed = sqrt(...)`），含 `minRange` / `maxRange`；
  - `pitchInterp`（M3/M6）：`pitchPosPoints[]`（升序）/ `pitchDegPoints[]`，α↔舵机位置分段线性插值；
- `pitchQuantStep`：俯仰目标量化步长（默认 0.005），避免射程噪声逐帧重置俯仰到位计时；
- `preSpeedMax`：预载最大转速；
- `speedDeadband`：转速目标死区 (tick/s)；
- `triggerOnPos` / `triggerOffPos`：扳机释放 / 关闭时目标舵机位置；
- `speedMax`：最大转速（实际来自 `flywheel.speedMax`）。

### AimMode 与上层（`TeleOpMainBase`）

`AimMode {BIG, SMALL, BOTH}` **不在 `Turret` 里**，而是 `TeleOpMainBase` 的内部枚举（默认 `BOTH`）。
它**只决定哪一侧允许发射**，不影响任何平转目标：

```java
allowedBig   = aimMode != AimMode.SMALL;
allowedSmall = aimMode != AimMode.BIG;
```

自动瞄准下按键（边沿触发）：GP2 `dpad_left → SMALL`、`dpad_right → BIG`、`dpad_up → BOTH`。
未被选中的一侧仍按自己的平分线瞄准并按预载规则驱动飞轮/俯仰，只是扳机恒关。

### 标定程序

平转参数一律用 `OpModes/TurretPanCalibration.java` 标定：Dashboard 参数 `bigTestPos` /
`smallTestPos` / `stickGain`，遥测两侧舵机位置、编码器电压与角度、期望/实测 yaw，
按"零位 → 传动比/方向 → 限位"三步回填 `YawController` 的静态字段。
