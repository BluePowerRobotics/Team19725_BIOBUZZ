package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Controllers.Turret.YawTravelEstimator;

import java.util.Locale;

/**
 * 炮台平转标定测试（双舵机，无电位器；不实例化完整 Turret）。
 *
 * <p><b>模式一：舵机位置标定</b>（{@link #measureTravelTime} = false）
 * <ul>
 *   <li>Dashboard 参数 {@link #bigTestPos} / {@link #smallTestPos}（0..1，每帧写入对应舵机）；</li>
 *   <li>手柄一操左/右摇杆 X 可微调并回写这两个静态字段；</li>
 *   <li>遥测显示舵机位置、按 {@link YawController} 当前静态参数换算出的期望 yaw，
 *       以及行程时间估计器给出的估计位置与估计 yaw（用于核对模型）。</li>
 * </ul>
 *
 * <p><b>模式二：满行程时间测量</b>（{@link #measureTravelTime} = true）
 * <ol>
 *   <li>用一操十字键左右选择要测的一侧（Big / Small），另一侧舵机保持零位不动；</li>
 *   <li>被测侧先**停到行程一端**（0.0），此时不计时；</li>
 *   <li>按 <b>A</b>：下发位置到**另一端**并<b>开始计时</b>；</li>
 *   <li>炮台转到头后按 <b>B</b>：<b>停止计时</b>，记录本方向耗时；</li>
 *   <li>按 <b>X</b>：把已记录各方向的<b>最小值</b>写入本侧
 *       {@link YawController#bigFullTravelTime} / {@link YawController#smallFullTravelTime}
 *       （本次会话立即生效），并提示抄回 Dashboard 以便下次 Init 保留；</li>
 *   <li>建议<b>至少做 3 个来回循环</b>，取最小值。</li>
 * </ol>
 *
 * <p><b>为什么取最小值</b>：操作手按键有 ~0.2~0.3 s 反应时间，会让测得时间偏长；
 * 偏长 ⇒ 估计偏慢 ⇒ 到位判得偏晚 ⇒ <b>偏安全</b>。取最小值可减小该偏差，
 * 再叠加 `YawController.travelTimeScale` 的保守系数作为第二重保险。
 *
 * <p><b>零位确认</b>：舵机与炮台完全耦合、位置绝对，把炮台转到"朝车头"时读到的舵机位置
 * 即为零位，需要调整时直接修改 {@link YawController} 中的固定常量
 * {@code bigServoZeroPos} / {@code smallServoZeroPos}。
 */
@Config
@Disabled
@TeleOp(name = "TurretPanCalibration", group = "Tests")
public class TurretPanCalibration extends LinearOpMode {

    /** 大炮台测试舵机位置 [0, 1] */
    public static double bigTestPos = 0.5;
    /** 小炮台测试舵机位置 [0, 1] */
    public static double smallTestPos = 0.5;
    /** 摇杆微调速率（位置/秒） */
    public static double stickPosRate = 0.3;

    /** 置 true 进入「满行程时间测量」模式 */
    public static boolean measureTravelTime = false;

    private static final class SideCal {
        final String label;
        final boolean big;
        final Servo servo;
        /** 该侧的行程时间估计器（与 {@link YawController} 同参数，用于核对模型） */
        final YawTravelEstimator estimator = new YawTravelEstimator();

        /** 本次测量中已记录的方向耗时（秒）；NaN = 未记录 */
        double legLowToHigh = Double.NaN;
        double legHighToLow = Double.NaN;

        SideCal(HardwareMap hardwareMap, boolean big) {
            this.big = big;
            this.label = big ? "Big" : "Small";
            this.servo = hardwareMap.get(Servo.class,
                    big ? YawController.SERVO_BIG : YawController.SERVO_SMALL);
        }

        double zeroPos() {
            return big ? YawController.getBigServoZeroPos() : YawController.getSmallServoZeroPos();
        }

        double radPerPos() {
            return big ? YawController.bigServoRadPerPos : YawController.smallServoRadPerPos;
        }

        double fullTravelTime() {
            return big ? YawController.bigFullTravelTime : YawController.smallFullTravelTime;
        }

        void setFullTravelTime(double value) {
            if (big) {
                YawController.bigFullTravelTime = value;
            } else {
                YawController.smallFullTravelTime = value;
            }
        }

        /** @return 已记录方向耗时中的最小值；无记录时 NaN */
        double minLegTime() {
            boolean hasLow = !Double.isNaN(legLowToHigh);
            boolean hasHigh = !Double.isNaN(legHighToLow);
            if (!hasLow && !hasHigh) {
                return Double.NaN;
            }
            if (!hasLow) {
                return legHighToLow;
            }
            if (!hasHigh) {
                return legLowToHigh;
            }
            return Math.min(legLowToHigh, legHighToLow);
        }
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        SideCal big = new SideCal(hardwareMap, true);
        SideCal small = new SideCal(hardwareMap, false);

        // ---- 满行程时间测量模式的状态 ----
        SideCal active = big;                 // 当前被测的一侧
        double parkedPos = 0.0;               // 被测侧舵机当前停在哪一端
        double nextLegPos = 1.0;              // 下一段要走到的一端
        boolean timing = false;               // 是否正在计时
        double legStartTime = 0;
        boolean lastA = false, lastB = false, lastX = false, lastLeft = false, lastRight = false;

        telemetry.addLine("Mode 1: servo position calibration");
        telemetry.addLine("Mode 2 (measureTravelTime=true): full travel time measurement");
        telemetry.addLine("GP1 Lstick X: adjust bigTestPos | Rstick X: adjust smallTestPos");
        telemetry.update();

        waitForStart();

        double lastTime = seconds();
        while (opModeIsActive()) {
            double now = seconds();
            double dt = now - lastTime;
            lastTime = now;
            if (dt <= 0 || dt > 0.5) {
                dt = 0.02;
            }

            if (!measureTravelTime) {
                // ============ 模式一：舵机位置标定 ============
                bigTestPos = clamp01(bigTestPos + gamepad1.left_stick_x * stickPosRate * dt);
                smallTestPos = clamp01(smallTestPos + gamepad1.right_stick_x * stickPosRate * dt);

                big.servo.setPosition(clamp01(bigTestPos));
                small.servo.setPosition(clamp01(smallTestPos));

                big.estimator.update(clamp01(bigTestPos), dt,
                        big.fullTravelTime(), YawController.travelTimeScale);
                small.estimator.update(clamp01(smallTestPos), dt,
                        small.fullTravelTime(), YawController.travelTimeScale);

                reportPositionMode(big, clamp01(bigTestPos));
                reportPositionMode(small, clamp01(smallTestPos));
            } else {
                // ============ 模式二：满行程时间测量 ============
                // 十字键左右切换被测侧：被测侧停到行程一端，另一侧保持零位
                if ((gamepad1.dpad_left && !lastLeft) || (gamepad1.dpad_right && !lastRight)) {
                    active = (active == big) ? small : big;
                    timing = false;
                    parkedPos = 0.0;
                    nextLegPos = 1.0;
                }
                lastLeft = gamepad1.dpad_left;
                lastRight = gamepad1.dpad_right;

                // A：开始一段计时（此刻才下发到另一端，舵机开始转动）
                if (gamepad1.a && !lastA) {
                    timing = true;
                    legStartTime = now;
                    active.servo.setPosition(nextLegPos);
                }
                lastA = gamepad1.a;

                // B：停止计时并记录本方向耗时
                if (gamepad1.b && !lastB) {
                    if (timing) {
                        double elapsed = now - legStartTime;
                        if (nextLegPos >= 1.0) {
                            active.legLowToHigh = elapsed;   // 0 → 1
                        } else {
                            active.legHighToLow = elapsed;   // 1 → 0
                        }
                        timing = false;
                        // 停到刚到达的一端，下一段走向另一端
                        parkedPos = nextLegPos;
                        nextLegPos = (nextLegPos >= 1.0) ? 0.0 : 1.0;
                    }
                }
                lastB = gamepad1.b;

                // X：把最小值写入本侧满行程时间
                if (gamepad1.x && !lastX) {
                    double minLeg = active.minLegTime();
                    if (!Double.isNaN(minLeg) && minLeg > 1e-3) {
                        active.setFullTravelTime(minLeg);
                    }
                }
                lastX = gamepad1.x;

                // 被测侧停在当前端（计时中才下发到另一端）；非被测侧保持零位
                SideCal idle = (active == big) ? small : big;
                idle.servo.setPosition(idle.zeroPos());
                if (!timing) {
                    active.servo.setPosition(parkedPos);
                }

                reportTravelMode(active, idle, timing, parkedPos, nextLegPos, now - legStartTime);
            }

            telemetry.update();
        }
    }

    /** 模式一遥测 */
    private void reportPositionMode(SideCal cal, double servoPos) {
        double zero = cal.zeroPos();
        double radPerPos = cal.radPerPos();
        double expectedYaw = (servoPos - zero) * radPerPos;
        double estPos = cal.estimator.getEstimatedPos();
        double estYaw = (estPos - zero) * radPerPos;

        telemetry.addLine("--- " + cal.label + " ---");
        telemetry.addData(cal.label + " servo pos", "%.4f", servoPos);
        telemetry.addData(cal.label + " expected yaw (deg)", "%.1f", Math.toDegrees(expectedYaw));
        telemetry.addData(cal.label + " est pos", "%.4f", estPos);
        telemetry.addData(cal.label + " est yaw (deg)", "%.1f", Math.toDegrees(estYaw));
        telemetry.addData(cal.label + " T_full (s)", "%.3f", cal.fullTravelTime());
    }

    /** 模式二遥测 */
    private void reportTravelMode(SideCal active, SideCal idle, boolean timing,
                                  double parkedPos, double nextLegPos, double elapsed) {
        telemetry.addLine("=== Travel time measurement ===");
        telemetry.addData("Active side", active.label);
        telemetry.addData("Timing", timing);
        telemetry.addData("Elapsed (s)", "%.3f", elapsed);
        telemetry.addData("Parked at pos", "%.1f", parkedPos);
        telemetry.addData("Next leg to pos", "%.1f", nextLegPos);
        telemetry.addData(active.label + " leg 0->1 (s)", fmt(active.legLowToHigh));
        telemetry.addData(active.label + " leg 1->0 (s)", fmt(active.legHighToLow));
        telemetry.addData(active.label + " min leg (s)", fmt(active.minLegTime()));
        telemetry.addData(active.label + " T_full set (s)", "%.3f", active.fullTravelTime());
        telemetry.addLine("A: start a leg (servo -> other end) | B: arrived | X: apply min to T_full");
        telemetry.addLine("Dpad L/R: switch side | do >=3 round trips, keep the minimum");
        telemetry.addData(idle.label + " servo pos (idle)", "%.4f", idle.zeroPos());
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "--" : String.format(Locale.US, "%.3f", v);
    }

    private static double clamp01(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}
