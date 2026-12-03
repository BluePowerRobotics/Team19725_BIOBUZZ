package org.firstinspires.ftc.teamcode.OpModes;

import org.firstinspires.ftc.teamcode.utility.DpadStepper;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;

/**
 * 平转整定台：用方向键给定阶跃式的目标角度，同时观察<b>解算层</b>
 * {@link YawController} 与<b>执行层</b> {@code YawControl} 的行为。
 *
 * <p><b>分层</b>：本 OpMode 只调用 {@link YawController#update(double)}（解算层：
 * ±yawRange 钳制 + ±2π 折返抑制），由它把目标与折返残差交给 {@code YawControl}
 * （执行层：tick 换算 + PIDSVA 位置闭环 + 驱动 {@code yawMotor}）。遥测按层分开输出
 * （{@link YawController#setTelemetry()} ≈ 解算层三项 + 执行层五项），不要在本类里
 * 重复打印同名键。
 *
 * <p><b>操作</b>
 * <ul>
 *   <li>一操 方向键 右 / 左 → 目标平转角 ±{@link #angleStepDeg} 度
 *       （按下即走一步，长按每 {@link #repeatPeriodMs} 毫秒再走一步）</li>
 *   <li>一操 A 键 → 目标角度归零</li>
 *   <li>一操 B 键 → 复位执行层积分/微分状态（不改变目标与机械位置）</li>
 *   <li>一操 X 键 → <b>折返抑制验证（两段式）</b>：第一次按下只是<b>布防</b>，把目标送到
 *       {@code −edge} 端点（{@code edge = yawRange − seamEpsDeg}，yawRange = π 时约 −179.5°，
 *       这是一次真实转动）；之后每次按下在 {@code +edge} / {@code −edge} 之间交替注入。
 *       <b>仅当 {@code yawRange ≈ π} 时</b>两端点才是"物理同一朝向"的两种表示，此时炮台应
 *       <b>完全不动</b>、只有 {@code Yaw seam error (deg)} 随注入跳变；若整圈扫过去，说明
 *       {@code yawSeamHysteresis} 太小或折返判据被绕过。用方向键或 A 键改目标会解除布防
 *       （遥测 {@code Seam test} 回到 arming 状态），避免停在中间位置时误触发整圈行程</li>
 * </ul>
 *
 * <p><b>整定</b>：增益与执行层参数在 Dashboard 的 {@code YawControl} 分组
 * （kP / kI / kD / kS / kV / kA / maxI / iZone / targetDeadbandTicks / onTarget*）；
 * 解算层参数在 {@code YawController} 分组（yawRange / yawSeamHysteresis）。
 * 把 {@code Yaw target}、{@code Yaw current}、{@code Yaw error}、{@code Yaw power}
 * 加入 plot 观察阶跃响应。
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
    /** 折返测试注入点距端点限位的余量（度），用于避开钳制边界的浮点抖动 */
    public static double seamEpsDeg = 0.5;

    private YawController yawController;
    /** 当前目标平转角（弧度）；每帧与钳制后的实际目标同步 */
    private double targetYaw = 0;
    /** 最近一次折返测试注入的目标角（弧度），用于 X 键交替注入 ±edge */
    private double seamInjected = 0;
    /**
     * 折返测试是否已"布防"：第一次按 X 只把炮台送到 −edge 端点（真实转动），
     * 布防后再次按 X 才在两端表示之间交替注入来验证抑制。任何手动改目标都会解除布防，
     * 避免炮台停在中间位置时误把一次 ±2π 的真实行程当成折返验证。
     */
    private boolean seamArmed = false;

    private final DpadStepper stepper = new DpadStepper();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        yawController = new YawController(hardwareMap, telemetry);

        telemetry.addLine("GP1 Dpad L/R: target yaw -/+ step | A: target=0 | B: reset controller");
        telemetry.addLine("GP1 X: seam test, 1st press arms (moves to -edge), next presses toggle; yawRange=pi");
        telemetry.addData("angleStepDeg", angleStepDeg);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // ---- 方向键步进目标角度 ----
            int dir = stepper.step(gamepad1.dpad_left, gamepad1.dpad_right, repeatPeriodMs);
            if (dir != 0) {
                targetYaw += dir * Math.toRadians(angleStepDeg);
                seamArmed = false;   // 手动改目标后需重新布防折返测试
            }

            // ---- 清零 / 复位 ----
            if (gamepad1.aWasPressed()) {
                targetYaw = 0;
                seamArmed = false;
            }
            if (gamepad1.bWasPressed()) {
                yawController.stop();
            }
            // ---- 折返抑制验证：两段式，第一次布防（送到 −edge），之后交替注入 ±edge ----
            if (gamepad1.xWasPressed()) {
                double edge = Math.max(0.0, YawController.yawRange - Math.toRadians(seamEpsDeg));
                if (!seamArmed) {
                    // 布防：把目标送到 −edge 端点。这是一次真实转动（≈180°），不是折返验证
                    seamInjected = -edge;
                    seamArmed = true;
                } else {
                    // 已布防：两端相差 2·edge ≈ 2π，仅在 yawRange ≈ π 时构成"同一朝向"
                    seamInjected = (seamInjected <= 0) ? edge : -edge;
                }
                targetYaw = seamInjected;
            }

            // ---- 位置闭环：只调解算层，执行层由 YawController 内部每帧推进 ----
            yawController.update(targetYaw);
            // 与钳制/折返抑制后的实际目标同步，避免在限位处持续累积步数
            targetYaw = yawController.getTargetYaw();

            // ---- 遥测：两层分别输出（解算层 target/error/seam + 执行层 current/rate/power/ticks）----
            yawController.setTelemetry();
            telemetry.addData("Seam test", seamArmed ? "HOLDING (toggle ±edge)" : "press X to arm (moves to -edge)");
            telemetry.addData("Seam test injected (deg)", "%.2f", Math.toDegrees(seamInjected));
            telemetry.addData("Seam test valid (yawRange=pi)", seamTestValid());
            telemetry.addData("angleStepDeg", angleStepDeg);
            telemetry.update();
        }

        yawController.stop();
    }

    /** 折返测试只在 ±yawRange 两端互为"同一朝向的两种表示"时成立，即 2·yawRange ≈ 2π */
    private static boolean seamTestValid() {
        return Math.abs(YawController.yawRange - Math.PI) < Math.toRadians(2.5);
    }

    /** 方向键步进器见 {@link DpadStepper} */
}