package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.utility.DpadStepper;
import org.firstinspires.ftc.teamcode.utility.Time;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 固定仰角下的射速模型标定台：逐距离「调转速直到进球」→ 记录 (R, ω) → 三点以上最小二乘
 * 拟合 {@code R² / ω² = A·R + B·R² + C} 并回填 {@code Shooter.BIG_PARAMS / SMALL_PARAMS}。
 *
 * <p><b>为什么这样标定</b>：仰角已由机械固定，射程只剩「转速」一个自由度，因此对每个发射器
 * 独立找一条 {@code ω(R)} 即可。模型写成 {@code R²/ω²} 的线性形式后，对样本 (R, ω) 只需
 * 解一个对称 3×3 法方程（见 {@link Shooter.SpeedModel#fit}），不需要迭代搜索。
 *
 * <p><b>现场流程</b>
 * <ol>
 *   <li>把车摆到某个测试距离（用卷尺量发射口到球门中心），把该距离填进 Dashboard 的
 *       {@link #testRangeBig} / {@link #testRangeSmall}；</li>
 *   <li>十字键 右/左 选当前操作侧（大球 / 小球）；十字键 上/下 调该侧目标转速；</li>
 *   <li>按住 B 打开该侧扳机、集球器强制送球，实打几发观察是否进球；不进球就改转速再来；</li>
 *   <li>进球的那一档转速下按 A 记录一个标定点（自动取 {@link #recordWindowSec} 秒内的
 *       稳态平均转速与当前距离）；</li>
 *   <li>换距离重复 2~4，<b>至少 3 个点</b>（推荐 4~5 个，覆盖 {@code minRange}、两三个中间点、
 *       {@code maxRange}）；</li>
 *   <li>LB 拟合大球 / RB 拟合小球 → 成功会直接写入 {@code Shooter} 静态参数，
 *       并把 A/B/C 与 R²、残差打到底部，抄进 {@code Shooter.static{}} 即固化。</li>
 * </ol>
 *
 * <p><b>按键（主控 gamepad1）</b>
 * <ul>
 *   <li>十字键 右 → 选大球；十字键 左 → 选小球；</li>
 *   <li>十字键 上 / 下 → 当前侧目标转速 ±{@link #speedStep}；</li>
 *   <li>A（按下） → 记录当前侧一个标定点；</li>
 *   <li>B（按住） → 打开当前侧扳机并送球（实打一球验证）；</li>
 *   <li>X（按下） → 撤销当前侧最后一个点；</li>
 *   <li>Y（按下） → 清空当前侧全部点；</li>
 *   <li>LB（按下） → 拟合大球并回填；RB（按下） → 拟合小球并回填。</li>
 * </ul>
 *
 * <p><b>注意</b>：本程序不读定位，射程完全由 Dashboard 输入，因此必须人工量准；
 * 拟合结果的射程区间会被设成样本的最小/最大距离，超出该区间时自动瞄准不解算（不开扳机）。
 */
@Config
@TeleOp(name = "SpeedModelCalibration", group = "Tuning")
public class SpeedModelCalibrationTuner extends LinearOpMode {

    // ---- 设备名（与 Turret.java 保持一致）----
    private static final String BIG_MOTOR = "shooterBig";
    private static final String BIG_TRIGGER_SERVO = "triggerBig";
    private static final String SMALL_MOTOR = "shooterSmall";
    private static final String SMALL_TRIGGER_SERVO = "triggerSmall";

    // ==================== Dashboard 可调参数 ====================

    /** 大球当前测试射程 (in)：发射口到球门中心的实测距离 */
    public static double testRangeBig = 60.0;
    /** 小球当前测试射程 (in)：语义同 {@link #testRangeBig} */
    public static double testRangeSmall = 60.0;

    /** 大球当前目标转速 (tick/s) */
    public static int targetSpeedBig = 0;
    /** 小球当前目标转速 (tick/s) */
    public static int targetSpeedSmall = 0;

    /** 十字键单次调节的转速步长 (tick/s) */
    public static int speedStep = 25;
    /** 长按十字键的连续步进周期（毫秒） */
    public static int repeatPeriodMs = 120;

    /**
     * 记录一个标定点时的稳态采样时长（秒）。
     *
     * <p>取 0.6 s（约 30 帧 @50 Hz）：足够跨过飞轮掉速后的回升过程，又不至于让操作手等太久。
     * 采样期间若转速误差始终不超过 {@link #steadyBandFrac}·目标，则该帧计入均值。
     */
    public static double recordWindowSec = 0.6;

    /** 稳态判据：|ω - ω*| ≤ max(band×ω*, 2×quantStep) 视为稳态（band 即本参数） */
    public static double steadyBandFrac = 0.05;

    // ==================== 部件 ====================

    private Shooter shooterBig;
    private Shooter shooterSmall;
    private Sweeper sweeper;

    // ==================== 运行时状态 ====================

    /** 一个大球标定点：(射程, 实测稳态转速) */
    private final List<Point> pointsBig = new ArrayList<>();
    /** 一个小球标定点：(射程, 实测稳态转速) */
    private final List<Point> pointsSmall = new ArrayList<>();

    /** 当前操作侧：true = 大球，false = 小球 */
    private boolean bigSide = true;

    /** 是否正在记录一个点 */
    private boolean recording = false;
    private boolean recordIsBig = true;
    private double recordRange = 0;
    private int recordTargetSpeed = 0;
    private double recordStartSec = 0;
    private double recordSumVelocity = 0;
    private int recordSamples = 0;
    private int recordDropped = 0;

    /** 最近一次拟合结果文本（成功或失败原因），显示在遥测底部 */
    private String fitMessageBig = "n/a";
    private String fitMessageSmall = "n/a";

    private final DpadStepper speedStepper = new DpadStepper();

    /** 标定点：一个射程对应一个实测稳态转速 */
    private static final class Point {
        final double range;
        final double speed;
        final int targetSpeed;

        Point(double range, double speed, int targetSpeed) {
            this.range = range;
            this.speed = speed;
            this.targetSpeed = targetSpeed;
        }
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooterBig = new Shooter(hardwareMap, telemetry,
                BIG_MOTOR, BIG_TRIGGER_SERVO, Shooter.BIG_PARAMS);
        shooterSmall = new Shooter(hardwareMap, telemetry,
                SMALL_MOTOR, SMALL_TRIGGER_SERVO, Shooter.SMALL_PARAMS);
        sweeper = new Sweeper(hardwareMap, telemetry);
        shooterBig.stop();
        shooterSmall.stop();
        sweeper.setStop();
        sweeper.update();

        telemetry.addLine("SpeedModelCalibration: R^2/omega^2 = A*R + B*R^2 + C");
        telemetry.addLine("Dpad R/L: select BIG/SMALL | Dpad U/D: speed +/-" + speedStep);
        telemetry.addLine("A: record point | B(hold): fire one | X: undo | Y: clear");
        telemetry.addLine("LB: fit BIG -> Shooter.BIG_PARAMS | RB: fit SMALL");
        telemetry.addLine("Set testRangeBig/Small on Dashboard (tape-measured, inches)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double now = Time.seconds();

            // ---- 侧别选择 ----
            if (gamepad1.dpad_right) {
                bigSide = true;
            }
            if (gamepad1.dpad_left) {
                bigSide = false;
            }

            // ---- 转速调节（十字键 上/下，长按连续步进）----
            int d = speedStepper.step(gamepad1.dpad_down, gamepad1.dpad_up, repeatPeriodMs);
            if (d != 0) {
                if (bigSide) {
                    targetSpeedBig = clamp(targetSpeedBig + d * speedStep,
                            0, Shooter.BIG_PARAMS.flywheel.speedMax);
                } else {
                    targetSpeedSmall = clamp(targetSpeedSmall + d * speedStep,
                            0, Shooter.SMALL_PARAMS.flywheel.speedMax);
                }
            }

            // ---- 扳机：B 按住 → 当前侧打开并强制送球 ----
            boolean fire = gamepad1.b;
            boolean triggerBig = fire && bigSide;
            boolean triggerSmall = fire && !bigSide;

            shooterBig.update(targetSpeedBig, triggerBig);
            shooterSmall.update(targetSpeedSmall, triggerSmall);
            if (triggerBig || triggerSmall) {
                sweeper.setGiveBall();
            } else {
                sweeper.setStop();
            }
            sweeper.update();

            // ---- A：开始记录一个标定点 ----
            if (gamepad1.a && !recording) {
                Shooter shooter = bigSide ? shooterBig : shooterSmall;
                double band = Math.max(steadyBandFrac * Math.abs(shooter.getTargetSpeed()), 40.0);
                if (shooter.getTargetSpeed() <= 0) {
                    fitMessage(bigSide, "record rejected: target speed is 0");
                } else if (Math.abs(shooter.getVelocity() - shooter.getTargetSpeed()) > band) {
                    fitMessage(bigSide, "record rejected: flywheel not steady yet");
                } else {
                    recording = true;
                    recordIsBig = bigSide;
                    recordRange = bigSide ? testRangeBig : testRangeSmall;
                    recordTargetSpeed = shooter.getTargetSpeed();
                    recordStartSec = now;
                    recordSumVelocity = 0;
                    recordSamples = 0;
                    recordDropped = 0;
                }
            }

            // ---- 记录窗口推进 ----
            if (recording) {
                Shooter shooter = recordIsBig ? shooterBig : shooterSmall;
                double band = Math.max(steadyBandFrac * Math.abs(recordTargetSpeed), 40.0);
                if (Math.abs(shooter.getVelocity() - recordTargetSpeed) <= band) {
                    recordSumVelocity += shooter.getVelocity();
                    recordSamples++;
                } else {
                    recordDropped++;
                }
                if (now - recordStartSec >= recordWindowSec) {
                    finishRecording();
                }
            }

            // ---- X：撤销当前侧最后一个点 ----
            if (gamepad1.xWasPressed()) {
                List<Point> list = bigSide ? pointsBig : pointsSmall;
                if (!list.isEmpty()) {
                    Point removed = list.remove(list.size() - 1);
                    fitMessage(bigSide, String.format(Locale.US,
                            "undo: R=%.1f in, w=%.0f tick/s", removed.range, removed.speed));
                }
            }

            // ---- Y：清空当前侧全部点 ----
            if (gamepad1.yWasPressed()) {
                (bigSide ? pointsBig : pointsSmall).clear();
                fitMessage(bigSide, "cleared");
            }

            // ---- LB / RB：拟合并回填 ----
            if (gamepad1.leftBumperWasPressed()) {
                fitAndApply(true);
            }
            if (gamepad1.rightBumperWasPressed()) {
                fitAndApply(false);
            }

            // ---- 遥测 ----
            telemetry.addLine("--- SpeedModelCalibration (side: " + (bigSide ? "BIG" : "SMALL") + ") ---");
            telemetry.addData("Test range big / small (in)", "%.1f / %.1f", testRangeBig, testRangeSmall);
            telemetry.addData("Target speed big / small (tick/s)", "%d / %d",
                    targetSpeedBig, targetSpeedSmall);
            emitShooter("shooterBig", shooterBig);
            emitShooter("shooterSmall", shooterSmall);
            if (recording) {
                telemetry.addData("Recording", "%s R=%.1f in, %d/%d steady frames",
                        recordIsBig ? "BIG" : "SMALL", recordRange, recordSamples,
                        recordSamples + recordDropped);
            }
            telemetry.addData("Points big / small", "%d / %d", pointsBig.size(), pointsSmall.size());
            emitPoints("Big", pointsBig);
            emitPoints("Small", pointsSmall);
            telemetry.addLine("--- Fit ---");
            telemetry.addData("Big", fitMessageBig);
            telemetry.addData("Small", fitMessageSmall);
            telemetry.addData("Current A/B/C (big)", "%.6g / %.6g / %.6g",
                    Shooter.BIG_PARAMS.speedModel.a, Shooter.BIG_PARAMS.speedModel.b,
                    Shooter.BIG_PARAMS.speedModel.c);
            telemetry.addData("Current A/B/C (small)", "%.6g / %.6g / %.6g",
                    Shooter.SMALL_PARAMS.speedModel.a, Shooter.SMALL_PARAMS.speedModel.b,
                    Shooter.SMALL_PARAMS.speedModel.c);
            telemetry.addData("Range big / small (in)", "%.1f..%.1f / %.1f..%.1f",
                    Shooter.BIG_PARAMS.speedModel.minRange, Shooter.BIG_PARAMS.speedModel.maxRange,
                    Shooter.SMALL_PARAMS.speedModel.minRange, Shooter.SMALL_PARAMS.speedModel.maxRange);
            telemetry.update();

            sleep(20);
        }

        shooterBig.stop();
        shooterSmall.stop();
        sweeper.setStop();
        sweeper.update();
    }

    // ==================== 采样 ====================

    private void finishRecording() {
        recording = false;
        if (recordSamples <= 0) {
            fitMessage(recordIsBig, "point rejected: no steady frame in window");
            return;
        }
        double meanSpeed = recordSumVelocity / recordSamples;
        List<Point> list = recordIsBig ? pointsBig : pointsSmall;
        list.add(new Point(recordRange, meanSpeed, recordTargetSpeed));
        fitMessage(recordIsBig, String.format(Locale.US,
                "point added: R=%.1f in, w=%.0f tick/s (target %d, %d frames)",
                recordRange, meanSpeed, recordTargetSpeed, recordSamples));
    }

    // ==================== 拟合与回填 ====================

    /**
     * 对指定侧做 3 参数最小二乘拟合；成功则写入 {@code Shooter} 静态参数，
     * 并把 A/B/C、R² 与每点残差打到遥测。
     *
     * @param big true = 大球，false = 小球
     */
    private void fitAndApply(boolean big) {
        List<Point> list = big ? pointsBig : pointsSmall;
        if (list.size() < 3) {
            fitMessage(big, String.format(Locale.US,
                    "fit failed: need >= 3 points, have %d", list.size()));
            return;
        }
        double[] ranges = new double[list.size()];
        double[] speeds = new double[list.size()];
        for (int i = 0; i < list.size(); i++) {
            ranges[i] = list.get(i).range;
            speeds[i] = list.get(i).speed;
        }
        Shooter.SpeedModel model = Shooter.SpeedModel.fit(ranges, speeds);
        if (model == null) {
            fitMessage(big, "fit failed: singular matrix or invalid samples "
                    + "(need >= 3 distinct ranges)");
            return;
        }

        // ---- 决定系数 R² 与每点转速残差（y = R²/ω² 空间线性，残差换算回 ω 更直观）----
        double meanY = 0;
        for (int i = 0; i < ranges.length; i++) {
            meanY += ranges[i] * ranges[i] / (speeds[i] * speeds[i]);
        }
        meanY /= ranges.length;
        double ssRes = 0;
        double ssTot = 0;
        StringBuilder residuals = new StringBuilder();
        for (int i = 0; i < ranges.length; i++) {
            double r = ranges[i];
            double w = speeds[i];
            double y = r * r / (w * w);
            double yHat = model.a * r + model.b * r * r + model.c;
            ssRes += (y - yHat) * (y - yHat);
            ssTot += (y - meanY) * (y - meanY);
            double wHat = (yHat > 0) ? r / Math.sqrt(yHat) : Double.NaN;
            residuals.append(String.format(Locale.US, "[R=%.1f w=%.0f wFit=%.0f err=%+.1f%%] ",
                    r, w, wHat, Double.isFinite(wHat) ? (wHat - w) / w * 100.0 : Double.NaN));
        }
        double r2 = (ssTot > 0) ? 1.0 - ssRes / ssTot : Double.NaN;

        // ---- 回填（同时把射程区间设成样本的最小/最大距离）----
        Shooter.Params params = big ? Shooter.BIG_PARAMS : Shooter.SMALL_PARAMS;
        params.speedModel.a = model.a;
        params.speedModel.b = model.b;
        params.speedModel.c = model.c;
        params.speedModel.minRange = model.minRange;
        params.speedModel.maxRange = model.maxRange;

        fitMessage(big, String.format(Locale.US,
                "fit OK: R2=%.5f, A=%.8g B=%.8g C=%.8g, range %.1f..%.1f in, %s",
                r2, model.a, model.b, model.c, model.minRange, model.maxRange, residuals));
    }

    private void fitMessage(boolean big, String message) {
        if (big) {
            fitMessageBig = message;
        } else {
            fitMessageSmall = message;
        }
    }

    // ==================== 遥测 ====================

    private void emitShooter(String tag, Shooter shooter) {
        telemetry.addData(tag + " speed target / current", "%d / %.0f",
                shooter.getTargetSpeed(), shooter.getVelocity());
        telemetry.addData(tag + " ready / power", "%s / %.2f",
                shooter.isReady() ? "RDY" : "-", shooter.getPower());
        telemetry.addData(tag + " bus voltage (V)", "%.1f", shooter.getBusVoltage());
    }

    private void emitPoints(String tag, List<Point> points) {
        for (int i = 0; i < points.size(); i++) {
            Point p = points.get(i);
            telemetry.addData(String.format(Locale.US, "%s#%d", tag, i + 1),
                    String.format(Locale.US, "R=%.1f in, w=%.0f tick/s (target %d)",
                            p.range, p.speed, p.targetSpeed));
        }
    }

    // ==================== 工具 ====================

    private static int clamp(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
