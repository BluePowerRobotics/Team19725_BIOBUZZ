完成以下测试opmode：
TurretTickTest: 用一操手柄左摇杆的左右方向控制yaw电机功率，用一操左右摇杆的上下方向分别控制仰角舵机旋转，用二操的左右摇杆控制扳机舵机旋转，在telemetry实时显示yaw电机的累计tick数和所有4个舵机的位置，用于标定超参。
TurretYawTest: 用一操手柄方向键步进 yaw 目标角（只调解决算层 YawController，由它每帧推进执行层 YawControl），用于标定 YawControl 的 PIDSVA 参数；X 键做两段式折返抑制验证——第一次按下只布防（把目标送到 −edge，yawRange = π 时为约 −179.5° 的真实转动），之后每次按下在 +edge / −edge 两个"物理同一朝向"的端点表示（+π−ε ↔ −π+ε）之间交替注入，此时炮台应完全不动、只让 Yaw seam error 跳变；方向键或 A 键改目标会解除布防。遥测按层输出：解算层 target/error/seam，执行层 current/rate/power/on target/ticks，另加 Seam test 状态与注入角。
FlywheelTest: 用一操手柄方向键上下和左右分别控制大球和小球飞轮目标速度，用于标定pid和超参。
TurretManualTest: 用二操手柄控制炮台：
左摇杆左右：yaw平转（目标角 = −摇杆 × yawRange，直接位置控制，不经过 updateManual 的速率积分）
大球 / 小球仰角：由 Dashboard 的 targetPitchBig / targetPitchSmall 直接设置，手柄不控制仰角
dpad上下：大球Shooter飞轮目标速度，范围0-最大速
dpad左右：小球Shooter飞轮目标速度，范围0-最大速
左bumper：小球扳机
右bumper：大球扳机
右trigger：intake 电机直通


