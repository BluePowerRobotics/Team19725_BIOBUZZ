package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.utility.DpadStepper;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Controllers.Turret.YawController;
import org.firstinspires.ftc.teamcode.Processors.Sensors.BallCounter;
import org.firstinspires.ftc.teamcode.Processors.Sensors.BreakBeamSensor;

/**
 * 炮台手动控制台：用二操完整驱动 {@link Turret}（平转 + 两个发射器），
 * 用于整体联调与手感确认。
 *
 * <p><b>手柄映射（二操）</b>
 * <ul>
 *   <li>左摇杆 左右 → <b>小球</b> yaw 平转（映射到 {@code [-yawRange, +yawRange]}）；
 *       约定"推右 → 顺时针（负 yaw）"</li>
 *   <li>右摇杆 左右 → <b>大球</b> yaw 平转（同样映射到 {@code [-yawRange, +yawRange]}）；
 *       两个炮台各自独立转动</li>
 *   <li>小球 / 大球仰角舵机位置 → 由 Dashboard 的 {@link #targetPitchSmall} /
 *       {@link #targetPitchBig} 直接设置，手柄不控制仰角</li>
 *   <li>方向键 上 / 下 → 大球飞轮目标转速 ±{@link #speedStep}，范围 0 至
 *       {@code Shooter.BIG_PARAMS.speedMax}</li>
 *   <li>方向键 右 / 左 → 小球飞轮目标转速 ±{@link #speedStep}，范围 0 至
 *       {@code Shooter.SMALL_PARAMS.speedMax}</li>
 *   <li>左 bumper → 小球扳机（按住释放）</li>
 *   <li>右 bumper → 大球扳机（按住释放）</li>
 *   <li>右扳机 RT → intake 电机功率（0~1，直通 {@code setPower}，不做闭环）</li>
 * </ul>
 * 方向键为"按下即走一步，长按每 {@link #repeatPeriodMs} 毫秒再走一步"。
 *
 * <p><b>球道控制（新增）</b>
 * <ul>
 *   <li>一操 <b>LB</b> → 吸球（intake + transfer 同时转，球进球道）</li>
 *   <li>一操 <b>RB</b> → 吐球（intake + transfer 同时反转，球退回地面）</li>
 *   <li>一操 <b>B</b> → 发球（<b>只转 transfer</b>，把球推向炮台）</li>
 *   <li>一操 <b>Y</b> → 清空球道计数（{@code RobotPosition.resetBallCount()}）</li>
 *   <li>二操 <b>LT / RT</b> → 手动直通功率：LT = 进料辊 intake，RT = 传球辊 transfer
 *       （推得越满功率越大）</li>
 *   <li>二操 <b>左摇杆 Y / 右摇杆 Y</b> → 进料辊 / 传球辊功率的附加微调
 *       （推下为负 = 反转，量程见 Dashboard 的 {@link #manualPowerTrimScale}）</li>
 * </ul>
 *
 * <p><b>球道计数方向</b>：由 {@link Sweeper} 依据本帧<b>实际下发</b>的功率自动得出
 * （{@link Sweeper#getBallLaneMode()}）：进料辊正转 → 进球 +1；传球辊单独正转 / 任一侧反转 → 出球 −1；
 * 停转 → 空闲（出球锁存逐帧衰减）。本 OpMode 直接持有 {@link BallCounter} 推进计数
 * （未初始化 RobotPosition），遥测 {@code Ball lane mode} 显示当前方向、{@code Ball count} 显示球数。
 *
 * <p><b>光电部分（与 {@code IntakeTest} 相同）</b>
 * 每帧调用 {@link BreakBeamSensor#update()}，实时显示原始电压 / 滤波电压 /
 * 阈值 / 遮挡判定 / alpha；threshold、alpha、resetFilter 在 Dashboard 可调。
 * 注意光电门"未遮挡 = 高电压、遮挡 = 低电压"，滤波电压<b>低于</b>阈值判定为遮挡。
 *
 * <p>遥测中的 {@code Fire ready big/small} 为对应侧 {@link Turret#update(double, double, int, boolean)}
 * 的返回值，即该侧当前是否具备发射条件（飞轮转速 + 俯仰 + 平转均到位）。
 */
@Config
@Disabled
@TeleOp(name = "TurretManualTest", group = "Tests")
public class TurretManualTest extends LinearOpMode {

    /** 每次按键的转速增量 (tick/s) */
    public static int speedStep = 100;
    /** 长按方向键的连续步进周期（毫秒） */
    public static int repeatPeriodMs = 120;

    /** 大球仰角舵机目标位置 [0,1]，由 Dashboard 直接设置 */
    public static double targetPitchBig = 0.5;
    /** 小球仰角舵机目标位置 [0,1]，由 Dashboard 直接设置 */
    public static double targetPitchSmall = 0.5;

    /** 光电门模拟输入在 Robot Configuration 中的名称 */
    private static final String BEAM_DEVICE = "breakBeam";

    // ==================== 球道控制参数（FTC Dashboard 实时生效） ====================

    /** 摇杆 Y 作为球道电机「附加微调」的量程（power，满偏对应此值） */
    public static double manualPowerTrimScale = 0.5;
    /** 球道电机功率上限（绝对值），防止摇杆与扳机叠加后把电机打过头 */
    public static double manualPowerMax = 1.0;
    /** 是否启用「二操手动直通球道电机」（关闭时一操按键独占控制） */
    public static boolean manualLaneControl = true;

    // ==================== 光电可调参数（FTC Dashboard 实时生效） ====================

    /** 归一化遮挡阈值 [0, 1]，滤波电压低于它即判定为遮挡 */
    public static double threshold = 0.5;
    /** EMA 平滑系数 (0, 1] */
    public static double alpha = 0.8;
    /** 置 true 时重置一次滤波器状态（仅上升沿生效） */
    public static boolean resetFilter = false;

    private Turret turretBig;
    private Turret turretSmall;

    /** 集球器（球道）：吸球 / 吐球 / 发球三态 + 手动直通功率 */
    private Sweeper sweeper;

    /** 球道计数器（内含唯一的光电门实例，本 OpMode 的采样点） */
    private BallCounter ballCounter;
    /** 光电门：复用 ballCounter 持有的同一实例，本类只读不采样 */
    private BreakBeamSensor beam;

    /** 手动直通的进料辊功率 [-1,1]（二操 LT / 左摇杆 Y） */
    private double manualIntakePower = 0;
    /** 手动直通的传球辊功率 [-1,1]（二操 RT / 右摇杆 Y） */
    private double manualTransferPower = 0;

    private double targetYawBig = 0;
    private double targetYawSmall = 0;
    private int targetSpeedBig = 0;
    private int targetSpeedSmall = 0;

    private final DpadStepper vertical = new DpadStepper();
    private final DpadStepper horizontal = new DpadStepper();

    /** 上一次的 resetFilter 值，用于检测上升沿 */
    private boolean lastResetFilter = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        turretBig.stop();
        turretSmall.stop();

        // ---- 集球器（球道）：吸球 / 吐球 / 发球 + 手动直通 ----
        sweeper = new Sweeper(hardwareMap, telemetry);

        // ---- 球道计数器：内含唯一的光电门实例 ----
        // 本 OpMode 不初始化 RobotPosition（无底盘/定位），因此 BallCounter 由本类直接持有并驱动；
        // 光电门只在此处采样一次，遥测复用同一实例的读数（重复采样会让 EMA 每帧推进两次）。
        ballCounter = new BallCounter(hardwareMap, BEAM_DEVICE);
        beam = ballCounter.getBreakBeam();

        telemetry.addLine("GP2 LstickX: small yaw | RstickX: big yaw");
        telemetry.addLine("pitch from Dashboard (targetPitchBig/Small)");
        telemetry.addLine("GP2 Dpad U/D: big speed | Dpad L/R: small speed");
        telemetry.addLine("GP2 LB: small trigger | RB: big trigger");
        telemetry.addLine("--- ball lane ---");
        telemetry.addLine("GP1 LB: eat | RB: output | B: give ball | Y: reset count");
        telemetry.addLine("GP2 LT: intake power | RT: transfer power");
        telemetry.addLine("GP2 LstickY/RstickY: trim intake/transfer power");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- 摇杆：仰角改由 Dashboard 设置，手柄只控制 yaw ----
            double pitchSmall = targetPitchSmall;
            double pitchBig = targetPitchBig;
            // 平转：左摇杆 X → 小球，右摇杆 X → 大球（两个炮台独立转动）。
            // 推右（axis = +1）→ 顺时针，对应负 yaw
            targetYawSmall = -gamepad2.left_stick_x * YawController.yawRange;
            targetYawBig = -gamepad2.right_stick_x * YawController.yawRange;

            // ---- 方向键步进飞轮目标转速 ----
            int v = vertical.step(gamepad2.dpad_down, gamepad2.dpad_up, repeatPeriodMs);
            int h = horizontal.step(gamepad2.dpad_left, gamepad2.dpad_right, repeatPeriodMs);
            targetSpeedBig = clamp(targetSpeedBig + v * speedStep, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
            targetSpeedSmall = clamp(targetSpeedSmall + h * speedStep, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);

            // ---- 扳机：按住释放 ----
            boolean triggerBig = gamepad2.right_bumper;
            boolean triggerSmall = gamepad2.left_bumper;

            // ---- 球道：二操手动直通（LT/RT 与摇杆 Y 微调）----
            updateManualLanePower();

            // ---- 球道：一操三态（吸球 / 吐球 / 发球）+ 清零计数 ----
            // 优先级：二操手动直通 > 一操按键 > 停转
            if (manualLaneControl) {
                sweeper.setRawPowers(manualIntakePower, manualTransferPower);
            } else if (gamepad1.right_bumper) {
                sweeper.setOutput();
            } else if (gamepad1.left_bumper) {
                sweeper.setEat();
            } else if (gamepad1.b) {
                sweeper.setGiveBall();
            } else {
                sweeper.setStop();
            }
            if (gamepad1.yWasPressed()) {
                ballCounter.reset();
            }

            // ---- 下发炮台目标 ----
            boolean readyBig = turretBig.update(targetYawBig, pitchBig, targetSpeedBig, triggerBig);
            boolean readySmall = turretSmall.update(targetYawSmall, pitchSmall, targetSpeedSmall, triggerSmall);

            // ---- 球道电机下发（必须在 setRawPowers 之后）----
            sweeper.update();

            // ---- 光电门采样 + 计数（唯一采样点）+ 滤波参数 ----
            updateBeam();

            // ---- 遥测 ----
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.addLine("--- manual targets ---");
            telemetry.addData("Target yaw big (deg)", "%.1f", Math.toDegrees(targetYawBig));
            telemetry.addData("Target yaw small (deg)", "%.1f", Math.toDegrees(targetYawSmall));
            telemetry.addData("Target speed big (tick/s)", targetSpeedBig);
            telemetry.addData("Target speed small (tick/s)", targetSpeedSmall);
            telemetry.addData("Target pitch big", "%.3f", targetPitchBig);
            telemetry.addData("Target pitch small", "%.3f", targetPitchSmall);
            telemetry.addData("Fire ready big", readyBig);
            telemetry.addData("Fire ready small", readySmall);
            telemetry.addData("speedStep", speedStep);
            telemetry.addData("Battery (V)", "%.2f", getBatteryVoltage());

            // ---- 球道遥测 ----
            telemetry.addLine("--- ball lane ---");
            telemetry.addData("Manual intake power", "%.3f", manualIntakePower);
            telemetry.addData("Manual transfer power", "%.3f", manualTransferPower);
            telemetry.addData("Intake power", "%.3f", sweeper.getPower());
            telemetry.addData("Intake velocity (tick/s)", "%.0f", sweeper.getVel());
            telemetry.addData("Transfer power", "%.3f", sweeper.getTransferPower());
            telemetry.addData("Transfer velocity (tick/s)", "%.0f", sweeper.getTransferVel());
            telemetry.addData("Ball lane mode", laneModeName(sweeper.getBallLaneMode()));
            telemetry.addData("Ball count", ballCounter.getCount());

            // ---- 光电遥测 ----
            telemetry.addData("Beam raw", "%.3f", beam.getRawVoltage());
            telemetry.addData("Beam filtered", "%.3f", beam.getVoltage());
            telemetry.addData("Beam threshold", "%.3f", beam.getThreshold());
            telemetry.addData("Beam blocked", beam.isBlocked() ? 1 : 0);
            telemetry.addData("Beam alpha", "%.3f", beam.getAlpha());
            telemetry.update();
        }

        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();
    }

    // ==================== 球道手动直通 ====================

    /**
     * 二操手动直通球道电机（直接轴映射，无需保持状态）：
     * <ul>
     *   <li>LT（模拟扳机） → 进料辊 intake 功率（0~1 正转）</li>
     *   <li>RT（模拟扳机） → 传球辊 transfer 功率（0~1 正转）</li>
     *   <li>左摇杆 Y → 进料辊附加微调（推下为负 = 反转）</li>
     *   <li>右摇杆 Y → 传球辊附加微调（推下为负 = 反转）</li>
     * </ul>
     * 最终功率 = 扳机值 + 摇杆微调，钳到 ±{@link #manualPowerMax}。
     */
    private void updateManualLanePower() {
        if (!manualLaneControl) {
            manualIntakePower = 0;
            manualTransferPower = 0;
            return;
        }
        manualIntakePower = clamp(gamepad2.left_trigger
                - gamepad2.left_stick_y * manualPowerTrimScale,
                -manualPowerMax, manualPowerMax);
        manualTransferPower = clamp(gamepad2.right_trigger
                - gamepad2.right_stick_y * manualPowerTrimScale,
                -manualPowerMax, manualPowerMax);
    }

    /** 球道计数方向的可读名（遥测用） */
    private static String laneModeName(int mode) {
        switch (mode) {
            case BallCounter.MODE_INTAKE:
                return "INTAKE";
            case BallCounter.MODE_OUTPUT:
                return "OUTPUT";
            default:
                return "IDLE";
        }
    }

    // ==================== 光电辅助 ====================

    /**
     * 球道计数推进 + 光电门参数应用。
     *
     * <p><b>采样点唯一</b>：光电门的 {@code update()} 只在 {@link BallCounter#update(int)} 内发生，
     * 本类不再单独调用 {@code beam.update()}（重复采样会让 EMA 每帧推进两次，
     * 读数与计数判定所用的状态不一致）。遥测直接读取 ballCounter 持有的同一实例。
     */
    private void updateBeam() {
        // 计数方向取 Sweeper 本帧实际下发的指令（与 RobotPosition 中的口径一致）
        ballCounter.update(sweeper.getBallLaneMode());

        // 上升沿重置滤波器
        if (resetFilter && !lastResetFilter) {
            beam.reset();
        }
        lastResetFilter = resetFilter;

        // 每帧应用 Dashboard 参数（带范围保护，避免非法值抛异常）
        beam.setThreshold(clamp(threshold, 0.0, 1.0));      // threshold ∈ [0, 1]
        beam.setAlpha(clamp(alpha, 0.01, 1.0));             // alpha ∈ (0, 1]
    }

    /** 取各 Hub 电压最小值（近似电池电压） */
    private double getBatteryVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            min = Math.min(min, sensor.getVoltage());
        }
        return min;
    }

    private static int clamp(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** 方向键步进器见 {@link DpadStepper} */
}
