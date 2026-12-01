package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.Sensors.MagnetSensor;

/**
 * 平转机构 PID 整定台 + 磁传感器绝对角标定：用方向键给定阶跃式的目标角度，
 * 观察 {@link YawController} 位置闭环的上升、超调与稳态误差。
 *
 * <p><b>操作</b>
 * <ul>
 *   <li>一操 方向键 右 / 左 → 目标平转角 ±{@link #angleStepDeg} 度
 *       （按下即走一步，长按每 {@link #repeatPeriodMs} 毫秒再走一步）</li>
 *   <li>一操 A 键 → 目标角度归零</li>
 *   <li>一操 B 键 → 复位控制器积分/微分状态（不改变目标与机械位置）</li>
 *   <li>一操 Y 键 → 记录"绝对角 0"参考（此刻炮台须被人工摆到朝车头方向）</li>
 *   <li>一操 X 键 → 磁传感器触发时记录当前位置，算出磁铁处的绝对角并写入
 *       {@code RobotPosition.magnetYaw}</li>
 * </ul>
 *
 * <p><b>绝对角标定步骤</b>
 * <ol>
 *   <li>把炮台人工摆到机械上朝车头（绝对角 y = 0）的位置，按 Y；</li>
 *   <li>用手柄把炮台转到磁铁标记位置，确认遥测 Magnet = TRIGGERED 后按 X；</li>
 *   <li>遥测 "Measured magnet yaw" 即该特定情况下的炮台绝对角，
 *       已自动写入 {@link RobotPosition#magnetYaw}，与磁传感器触发值一致。</li>
 * </ol>
 *
 * <p><b>整定</b>：在 FTC Dashboard 的 {@code YawController} 分组中实时修改
 * kP / kI / kD / kS / kV / iZone，并把遥测中的 target / current / error / power
 * 加入 plot，观察阶跃响应。
 *
 * <p>注意 {@link YawController#yawRange} 会钳制目标角度；需要更大行程时先在
 * Dashboard 上把 {@code yawRange} 调大。目标角度会与钳制后的实际目标保持同步，
 * 因此到达限位后不会"空攒"步数。
 */
@Config
@TeleOp(name = "TurretYawTest", group = "Tests")
public class TurretYawTest extends LinearOpMode {

    /** 每次按键的角度增量（度） */
    public static double angleStepDeg = 10.0;
    /** 长按方向键的连续步进周期（毫秒） */
    public static int repeatPeriodMs = 150;

    private YawController yawController;
    /** 当前目标平转角（绝对角 y，弧度）；每帧与钳制后的实际目标同步 */
    private double targetYaw = 0;

    /** 磁传感器（标定绝对角用）；未接时降级为 null */
    private MagnetSensor magnetSensor;

    /** 绝对角 0 参考处的相对角 x（按 Y 记录） */
    private double zeroRelYaw = 0;
    private boolean zeroRecorded = false;

    /** 磁铁触发处测得的绝对角 y（按 X 计算） */
    private double measuredMagnetYaw = 0;
    private boolean magnetMeasured = false;

    private final DpadStepper stepper = new DpadStepper();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        yawController = new YawController(hardwareMap, telemetry);
        // 磁传感器独立于 RobotPosition 创建：本程序不启动定位，只做绝对角标定
        try {
            magnetSensor = new MagnetSensor(hardwareMap, "magnetSensor");
        } catch (RuntimeException e) {
            magnetSensor = null;
        }

        telemetry.addLine("GP1 Dpad L/R: target yaw -/+ step | A: target=0 | B: reset controller");
        telemetry.addLine("GP1 Y: record absolute-0 reference | X: measure magnet yaw (magnet triggered)");
        telemetry.addData("angleStepDeg", angleStepDeg);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // ---- 方向键步进目标角度 ----
            int dir = stepper.step(gamepad1.dpad_left, gamepad1.dpad_right, repeatPeriodMs);
            targetYaw += dir * Math.toRadians(angleStepDeg);

            // ---- 清零 / 复位 ----
            if (gamepad1.aWasPressed()) {
                targetYaw = 0;
            }
            if (gamepad1.bWasPressed()) {
                yawController.stop();
            }

            // ---- 磁传感器绝对角标定 ----
            boolean magnet = magnetSensor != null && magnetSensor.update();
            if (gamepad1.yWasPressed()) {
                // 此刻炮台须被人工摆到绝对角 y = 0（朝车头）
                zeroRelYaw = yawController.getCurrentRelativeYaw();
                zeroRecorded = true;
            }
            if (gamepad1.xWasPressed() && zeroRecorded && magnet) {
                // y = x + x0，且 x0 = -x_zero → 磁铁处 y = x_magnet - x_zero
                measuredMagnetYaw = yawController.getCurrentRelativeYaw() - zeroRelYaw;
                magnetMeasured = true;
                RobotPosition.magnetYaw = measuredMagnetYaw;
            }

            // ---- 位置闭环 ----
            yawController.update(targetYaw);
            // 与钳制后的实际目标同步，避免在限位处持续累积步数
            targetYaw = yawController.getTargetYaw();

            // ---- 遥测 ----
            telemetry.addData("Yaw target (deg)", "%.2f", Math.toDegrees(targetYaw));
            telemetry.addData("Yaw current (deg)", "%.2f", Math.toDegrees(yawController.getCurrentYaw()));
            telemetry.addData("Yaw error (deg)", "%.2f",
                    Math.toDegrees(targetYaw - yawController.getCurrentYaw()));
            telemetry.addData("Yaw power", "%.4f", yawController.getPower());
            telemetry.addData("Yaw on target", yawController.isOnTarget());
            telemetry.addData("Yaw ticks", yawController.yawControl.getCurrentTicks());
            telemetry.addData("Magnet", magnet ? "TRIGGERED" : "clear");
            telemetry.addData("Absolute-0 recorded", zeroRecorded
                    ? String.format("%.1f deg", Math.toDegrees(zeroRelYaw)) : "press Y at yaw=0");
            telemetry.addData("Measured magnet yaw (deg)", magnetMeasured
                    ? String.format("%.1f", Math.toDegrees(measuredMagnetYaw)) : "press X when magnet");
            telemetry.addData("angleStepDeg", angleStepDeg);
            telemetry.update();
        }

        yawController.stop();
    }

    /**
     * 方向键"按下即走一步、长按按周期连续步进"的辅助器。
     * 松开或换向时计时复位，因此换向立刻响应。
     */
    private static class DpadStepper {
        private int lastDir = 0;
        private long nextTime = 0;

        /**
         * @param negative 负方向键是否按下
         * @param positive 正方向键是否按下
         * @param periodMs 长按连续步进周期（毫秒）
         * @return 本帧应施加的步进方向 (-1 / 0 / +1)
         */
        int step(boolean negative, boolean positive, int periodMs) {
            int dir = (positive ? 1 : 0) - (negative ? 1 : 0);
            if (dir == 0) {
                lastDir = 0;
                return 0;
            }
            long now = System.currentTimeMillis();
            if (dir != lastDir || now >= nextTime) {
                lastDir = dir;
                nextTime = now + periodMs;
                return dir;
            }
            return 0;
        }
    }
}