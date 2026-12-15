完成以下测试opmode：

TurretPanCalibration: 平转机构标定台，直接驱动两个平转舵机（`yawBig` / `yawSmall`）并读取两个绝对编码器（`encoderBig` / `encoderSmall`），用于标定 `YawController` 的静态参数。
- 不实例化 `Turret`：避免飞轮/扳机/俯仰介入，也不占用平转执行器。
- Dashboard 参数：`bigTestPos`（0.5）、`smallTestPos`（0.5）每帧写入对应舵机；`stickGain`（0.0015）为摇杆微调灵敏度（位置/帧）。
- 一操左摇杆 X 微调大炮台位置、右摇杆 X 微调小炮台位置，并把结果回写到 `bigTestPos` / `smallTestPos`（钳在 0..1）。
- 遥测：每侧的舵机位置、编码器电压 (V)、编码器角度 (deg)、按当前参数换算的期望 yaw (deg) 与实测 yaw (deg)，另有 `bigYawRange (deg)` / `smallYawRange (deg)` 与 `stickGain`。
- 标定流程三步：① 零位（炮口朝车头 → 填 `bigServoZeroPos` / `smallServoZeroPos`，读编码器角 → 填 `bigEncoderZeroRad` / `smallEncoderZeroRad`）；② 传动比与方向（给已知位置增量 Δpos，量出实际转角 Δyaw → `servoRadPerPos = Δyaw/Δpos`；同时读 Δenc → `encoderRadPerYaw = Δenc/Δyaw`，方向不对改 `encoderDir`）；③ 限位（把 `servoMinPos` / `servoMaxPos` 设成机械安全区间）。

FlywheelTest: 用一操手柄方向键上下和左右分别控制大球和小球飞轮目标速度，用于标定pid和超参。

TurretManualTest: 用二操手柄同时控制两个 `Turret` 实例（`turretBig` = `Turret.Side.BIG`、`turretSmall` = `Turret.Side.SMALL`）：
- 左摇杆左右：两侧平转同时驱动（`targetYaw = −摇杆 × max(YawController.bigYawRange, YawController.smallYawRange)`，直接位置下发，不走 `updateManual` 的速率积分；两侧各由自己的 `yawController` 按本侧 `bigYawRange` / `smallYawRange` 再钳制）；两侧各由自己的 `yawController` 执行，分别调 `update(targetYaw, pitchBig, targetSpeedBig, triggerBig)` 与 `update(targetYaw, pitchSmall, targetSpeedSmall, triggerSmall)`。
- 大球 / 小球仰角：由 Dashboard 的 `targetPitchBig` / `targetPitchSmall` 直接设置，手柄不控制仰角。
- dpad上下：大球 `Shooter` 飞轮目标速度（±`speedStep`，范围 0 至 `Shooter.BIG_PARAMS.flywheel.speedMax`）。
- dpad左右：小球 `Shooter` 飞轮目标速度（±`speedStep`，范围 0 至 `Shooter.SMALL_PARAMS.flywheel.speedMax`）。
- 左bumper：小球扳机；右bumper：大球扳机。
- 右trigger：intake 电机直通功率。
- 遥测：两侧 `setTelemetry()`（Yaw/发射器分节）、`Fire ready big/small`（`update` 返回值）、`Firing big/small`（`isFiring()`）、目标 yaw/转速/俯仰、光电门原始/滤波电压与遮挡判定。
