package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Processors.Sensors.AnalogEncoder;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 平转机构标定台：直接驱动两个平转舵机（{@code yawBig / yawSmall}）并读取两个绝对编码器
 * （{@code encoderBig / encoderSmall}），用于标定 {@link YawController} 的静态参数。
 *
 * <p><b>不实例化 {@link org.firstinspires.ftc.teamcode.Controllers.Turret.Turret}</b>：
 * 避免飞轮/扳机/俯仰介入，也不占用平转执行器。
 *
 * <p><b>操作</b>
 * <ul>
 *   <li>Dashboard 的 {@code bigTestPos / smallTestPos}（0..1）每帧写入对应舵机；</li>
 *   <li>一操左摇杆 X 微调大炮台位置、右摇杆 X 微调小炮台位置（并回写静态字段）；</li>
 *   <li>遥测给出每侧的舵机位置、编码器电压/角度、按当前参数换算的"期望 yaw / 实测 yaw"。</li>
 * </ul>
 *
 * <p><b>标定步骤</b>
 * <ol>
 *   <li><b>零位</b>：小幅摆动舵机找到炮口朝车头（yaw = 0）的位置 → 填
 *       {@code bigServoZeroPos / smallServoZeroPos}；读该处编码器角度 → 填
 *       {@code bigEncoderZeroRad / smallEncoderZeroRad}；</li>
 *   <li><b>比例与方向</b>：给一侧舵机一个已知位置增量（如 0.25），用外部量角器/几何关系读出炮台
 *       实际转角 Δyaw，则 {@code servoRadPerPos = Δyaw / Δpos}（方向不对取负）；
 *       同时读编码器角度变化 Δenc，则 {@code encoderRadPerYaw = Δenc / Δyaw}（方向不对改
 *       {@code encoderDir}）；</li>
 *   <li><b>限位</b>：把 {@code servoMinPos / servoMaxPos} 设为机械安全区间（左右各留余量）；</li>
 *   <li>回填：把标定值写入 {@link YawController} 对应静态字段的默认值，或在 Dashboard 中保持。</li>
 * </ol>
 *
 * <p><b>校验</b>：在覆盖行程的两三个位置比较遥测中的"期望 yaw"与"实测 yaw"，偏差应小于
 * {@link YawController#onTargetToleranceRad}（默认 0.03 rad ≈ 1.7°）；若偏差随位置线性增大，
 * 说明 {@code servoRadPerPos} 或 {@code encoderRadPerYaw} 未标定好。
 */
@Config
@TeleOp(name = "TurretPanCalibration", group = "Tests")
public class TurretPanCalibration extends LinearOpMode {

    /** 大炮台测试舵机位置 (0..1) */
    public static double bigTestPos = 0.5;
    /** 小炮台测试舵机位置 (0..1) */
    public static double smallTestPos = 0.5;
    /** 摇杆微调灵敏度（位置/帧） */
    public static double stickGain = 0.0015;

    private Servo bigServo;
    private Servo smallServo;
    private AnalogEncoder bigEncoder;
    private AnalogEncoder smallEncoder;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        bigServo = hardwareMap.get(Servo.class, YawController.SERVO_BIG);
        smallServo = hardwareMap.get(Servo.class, YawController.SERVO_SMALL);
        bigEncoder = new AnalogEncoder(hardwareMap.get(AnalogInput.class, YawController.ENCODER_BIG),
                YawController.bigEncVoltMin, YawController.bigEncVoltMax, YawController.encoderAlpha);
        smallEncoder = new AnalogEncoder(hardwareMap.get(AnalogInput.class, YawController.ENCODER_SMALL),
                YawController.smallEncVoltMin, YawController.smallEncVoltMax, YawController.encoderAlpha);

        telemetry.addLine("Pan calibration: edit bigTestPos/smallTestPos in Dashboard, or move sticks");
        telemetry.addLine("1) zero pos  2) servoRadPerPos & encoderRadPerYaw  3) min/max pos");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            bigTestPos = clamp01(bigTestPos + gamepad1.left_stick_x * stickGain);
            smallTestPos = clamp01(smallTestPos + gamepad1.right_stick_x * stickGain);

            bigServo.setPosition(bigTestPos);
            smallServo.setPosition(smallTestPos);

            // 每帧各采样一次（唯一硬件读取点）
            double bigAngle = bigEncoder.update();
            double smallAngle = smallEncoder.update();

            telemetry.addLine("-- BIG --");
            telemetry.addData("Big servo pos", "%.4f", bigTestPos);
            telemetry.addData("Big encoder voltage (V)", "%.4f", bigEncoder.getVoltage());
            telemetry.addData("Big encoder (deg)", "%.2f", Math.toDegrees(bigAngle));
            telemetry.addData("Big yaw expected (deg)", "%.2f",
                    Math.toDegrees(expectedYaw(bigTestPos, YawController.bigServoZeroPos,
                            YawController.bigServoRadPerPos)));
            telemetry.addData("Big yaw measured (deg)", "%.2f",
                    Math.toDegrees(measuredYaw(bigAngle, YawController.bigEncoderZeroRad,
                            YawController.bigEncoderRadPerYaw, YawController.bigEncoderDir)));

            telemetry.addLine("-- SMALL --");
            telemetry.addData("Small servo pos", "%.4f", smallTestPos);
            telemetry.addData("Small encoder voltage (V)", "%.4f", smallEncoder.getVoltage());
            telemetry.addData("Small encoder (deg)", "%.2f", Math.toDegrees(smallAngle));
            telemetry.addData("Small yaw expected (deg)", "%.2f",
                    Math.toDegrees(expectedYaw(smallTestPos, YawController.smallServoZeroPos,
                            YawController.smallServoRadPerPos)));
            telemetry.addData("Small yaw measured (deg)", "%.2f",
                    Math.toDegrees(measuredYaw(smallAngle, YawController.smallEncoderZeroRad,
                            YawController.smallEncoderRadPerYaw, YawController.smallEncoderDir)));

            telemetry.addData("bigYawRange (deg)", "%.2f",
                    Math.toDegrees(YawController.bigYawRange));
            telemetry.addData("smallYawRange (deg)", "%.2f",
                    Math.toDegrees(YawController.smallYawRange));
            telemetry.addData("stickGain", stickGain);
            telemetry.update();
        }
    }

    /** 舵机位置 → 期望炮台角 (rad)：与 {@link YawController} 的目标换算同式 */
    private static double expectedYaw(double pos, double zeroPos, double radPerPos) {
        double r = (Double.isFinite(radPerPos) && Math.abs(radPerPos) > 1e-9) ? radPerPos : 1.0;
        return (pos - zeroPos) * r;
    }

    /** 编码器角度 → 实测炮台角 (rad)：与 {@link YawController} 的实测换算同式 */
    private static double measuredYaw(double encAngle, double zeroRad,
                                      double radPerYaw, double dir) {
        double ratio = (Double.isFinite(radPerYaw) && Math.abs(radPerYaw) > 1e-9) ? radPerYaw : 1.0;
        return Vector2D.normalizeAngle(dir * (encAngle - zeroRad) / ratio);
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
