package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * 单个电机的加速 / 制动速度曲线测试（底盘电机一致性排查）。
 *
 * <p><b>测什么</b>：只给被选中的一个电机加电，按「静止 → 满功率 → 断电」三段记录，
 * 一次测试得到同一条曲线上的三类信息：
 * <ol>
 *   <li><b>起速</b>：从静止到满速的加速曲线 → 首次达到稳态速度 63.2%（τ）与 90% 的时间；</li>
 *   <li><b>极速</b>：满功率段末尾窗口内的稳态速度均值 / 标准差，以及段内最大速度；
 *       几个电机逐一跑完，比较稳态速度即可判断「极速差异」；</li>
 *   <li><b>制动</b>：断电（{@code setPower(0)}）后到速度降到 5% 稳态速度的时间与平均减速度；
 *       零功率行为由 {@link #useBrake} 选择 BRAKE（与底盘一致）或 FLOAT（纯滑行）。</li>
 * </ol>
 *
 * <p><b>为什么这么测</b>：车体停止瞬间向一侧微偏、平移画弧，常见原因是四个驱动电机的
 * 出力/转速/机械阻力/制动能力不一致。本 OpMode 让同一个电机在相同功率下令其自由转，
 * 把每个电机的曲线记成 CSV，用 {@code tools/tuning/analyze_motor_curves.py} 叠图对比，
 * 区分「电机个体差异 / 机械阻力差异 / 接插件供电差异」。
 *
 * <p><b>接线</b>：被测电机需接上编码器线（同一端口的编码器），程序用
 * {@code RUN_WITHOUT_ENCODER} 开环输出功率（不启用 hub 内置速度环），
 * 编码器只用于读取 {@code getVelocity()} / {@code getCurrentPosition()}。
 * 若曲线里速度恒为 0，说明编码器无信号或电机未转。
 *
 * <p><b>操作</b>：Init 前把机器人垫高、被测轮悬空；在 FTC Dashboard → Config →
 * {@code MotorSpeedCurveTuner} 里把 {@link #motorName} 改成被测电机名（如 fL / bL / fR / bR），
 * 按 START 自动跑一次；之后按 A 重跑（换电机名后再按 A 即可测下一个电机），
 * 按住 X 立即断电中止。每次测试写入
 * {@code <RC 外部存储>/tuning/motor_<电机名>_<时间戳>.csv}。
 *
 * <p><b>CSV 格式</b>：注释行以 {@code #} 开头；数据列为
 * {@code t,phase,power,velocity,position,current,vbus}
 * = 时间(s)、阶段(0=静止基线,1=加电,2=断电后)、指令功率、转速(tick/s，带符号)、
 * 位置(tick)、电流(A)、母线电压(V)。
 *
 * <p><b>两种取数据方式</b>（拿不到 RC 外部存储文件时用第二条）：
 * <ul>
 *   <li><b>RC 文件</b>（始终写）：{@code <RC 外部存储>/tuning/motor_<电机名>_<时间戳>.csv}，
 *       用 {@code adb pull} 或 RC 文件管理器取出；</li>
 *   <li><b>FTC Dashboard → Logging</b>：{@link #dashboardLog} 为 true（默认）时，每个采样点
 *       实时发布扁平遥测键 {@code t/phase/power/velocity/position/current/vbus}。
 *       在 Logging 面板先点 Start 再跑测试，结束后 Stop 并下载 CSV。离线脚本
 *       {@code tools/tuning/analyze_motor_curves.py} 直接可读这份 Dashboard CSV
 *       （非数值列自动忽略）。</li>
 * </ul>
 *
 * <p><b>可调参数</b>（FTC Dashboard → Config → MotorSpeedCurveTuner，运行期实时生效，
 * 下一次按 A 时读取）：{@link #motorName}、{@link #power}、{@link #idleSec}、
 * {@link #accelSec}、{@link #steadyWindowSec}、{@link #brakeSec}、{@link #useBrake}、
 * {@link #dashboardLog}。
 *
 * <p>注意：只给一个电机加电，其他电机保持断电；测完把 {@link #motorName} 改回默认值，
 * 避免误操作。所有结果仅用于台架排查，不参与比赛逻辑。
 */
@Config
@Disabled
@TeleOp(name = "Tune Motor Curve", group = "Tuning")
public class MotorSpeedCurveTuner extends LinearOpMode {

    // ==================== 可调参数（FTC Dashboard → Config 实时生效） ====================

    /** 被测电机在 Robot Configuration 中的设备名：fL / bL / fR / bR（每次按 A 重跑时重新读取） */
    public static String motorName = "fL";
    /** 加电功率（满速 = ±1.0；负值 = 反转）。默认 +1.0 */
    public static double power = 1.0;
    /** 静止基线记录时长 (s)：加电前先确认编码器读数为 0 */
    public static double idleSec = 0.5;
    /** 满功率加速 + 稳态记录时长 (s) */
    public static double accelSec = 3.0;
    /** 取稳态速度均值的窗口长度 (s)，位于满功率段末尾 */
    public static double steadyWindowSec = 0.5;
    /** 断电后制动 / 滑行记录时长 (s) */
    public static double brakeSec = 3.0;
    /** 断电时的零功率行为：true = BRAKE（与底盘一致），false = FLOAT（纯滑行） */
    public static boolean useBrake = true;
    /**
     * 每个采样点实时发布到 Dashboard 遥测（键名与 CSV 列一致：t/phase/power/velocity/position/current/vbus），
     * 供 FTC Dashboard → Logging 录成 CSV（拿不到 RC 外部存储文件时用）。每个采样点会 update 一次遥测，
     * 采样频率略降但仍足够画曲线；不需要时置 false。
     */
    public static boolean dashboardLog = true;

    // ==================== 采样缓存 ====================

    /** 一次测试的最大采样数（约 7 s、50 Hz 下约 350 个点，留足余量） */
    private static final int MAX_SAMPLES = 20000;

    private final double[] timeArr = new double[MAX_SAMPLES];
    private final double[] velArr = new double[MAX_SAMPLES];
    private final int[] phaseArr = new int[MAX_SAMPLES];
    private final int[] posArr = new int[MAX_SAMPLES];
    private int sampleCount = 0;

    private final TuningLogger logger = new TuningLogger();
    private final ElapsedTime timer = new ElapsedTime();
    private DcMotorEx motor;

    // ==================== 本次测试的结果 ====================

    private boolean hasResult = false;
    private double vSteady = Double.NaN;
    private double vMax = Double.NaN;
    private double tau63 = Double.NaN;
    private double t90 = Double.NaN;
    private double tBrake = Double.NaN;
    private double decelAvg = Double.NaN;
    private double steadySd = Double.NaN;
    /** 本次测试的错误 / 提示（正常为空） */
    private String lastMessage = "";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        telemetry.addLine("Motor speed-curve tuner: rest -> full power -> stop");
        telemetry.addLine("Set motorName in Dashboard: Config -> MotorSpeedCurveTuner");
        telemetry.addLine("A: run again    X (hold): stop motor / abort");
        telemetry.addLine("Lift the robot so the tested wheel spins freely; test ONE motor at a time.");
        telemetry.addLine("Dashboard Logging: " + (dashboardLog
                ? "ON — record with Dashboard Logging (keys t/phase/power/velocity/...); Start before A/START"
                : "OFF (CSV still written to RC storage)"));
        telemetry.update();

        waitForStart();

        // 按 START 后自动跑一次
        runTest();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                runTest();
            }
            if (gamepad1.xWasPressed()) {
                stopMotorQuietly();
            }
            showResult();
            telemetry.update();
            idle();
        }

        stopMotorQuietly();
        logger.close();
    }

    /**
     * 执行一次完整测试：静止基线 → 满功率加速/稳态 → 断电制动/滑行。
     * 每次都被 A 键或 START 触发；重新从 Robot Configuration 取电机（支持热改 motorName）。
     */
    private void runTest() {
        stopMotorQuietly();
        logger.close();

        sampleCount = 0;
        hasResult = false;
        lastMessage = "";
        vSteady = vMax = tau63 = t90 = tBrake = decelAvg = steadySd = Double.NaN;

        String name = (motorName == null) ? "" : motorName.trim();
        if (name.isEmpty()) {
            lastMessage = "motorName is empty";
            return;
        }
        try {
            motor = hardwareMap.get(DcMotorEx.class, name);
        } catch (RuntimeException e) {
            motor = null;
            lastMessage = "Motor '" + name + "' not found in Robot Configuration";
            return;
        }

        // 开环输出（不启用 hub 内置速度环）；编码器只用来读速度/位置。
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(useBrake
                ? DcMotor.ZeroPowerBehavior.BRAKE
                : DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);

        String safeName = name.replaceAll("[^A-Za-z0-9_.-]", "_");
        logger.start(hardwareMap.appContext, "motor_" + safeName);
        logger.log("# motor speed curve: rest -> power -> stop");
        logger.log(String.format(Locale.US,
                "# motorName=%s power=%.3f idleSec=%.3f accelSec=%.3f steadyWindowSec=%.3f brakeSec=%.3f useBrake=%s",
                name, clampPower(power), idleSec, accelSec, steadyWindowSec, brakeSec, useBrake));
        logger.log("# columns: t(s),phase(0=idle,1=powered,2=stopped),power,velocity(tick/s),position(tick),current(A),vbus(V)");

        final double p = clampPower(power);
        timer.reset();

        // ---- 阶段 0：静止基线（确认编码器读数为 0，排除零点漂移） ----
        while (opModeIsActive() && timer.seconds() < idleSec) {
            sample(timer.seconds(), 0, 0.0);
            if (gamepad1.x) {
                abortTest("aborted in idle");
                return;
            }
            idle();
        }

        // ---- 阶段 1：满功率加速 + 稳态 ----
        logger.log("# --- power on ---");
        final double tOn = timer.seconds();
        motor.setPower(p);
        while (opModeIsActive() && timer.seconds() - tOn < accelSec) {
            sample(timer.seconds(), 1, p);
            if (gamepad1.x) {
                abortTest("aborted while powered");
                return;
            }
            idle();
        }

        // ---- 阶段 2：断电制动 / 滑行 ----
        logger.log("# --- power off ---");
        final double tOff = timer.seconds();
        motor.setPower(0);
        while (opModeIsActive() && timer.seconds() - tOff < brakeSec) {
            sample(timer.seconds(), 2, 0.0);
            if (gamepad1.x) {
                abortTest("aborted while braking");
                return;
            }
            idle();
        }

        if (!opModeIsActive()) {
            stopMotorQuietly();
            logger.close();
            return;
        }

        computeResult(name, p);
        logger.close();
    }

    /**
     * 采样一次：读速度 / 位置 / 电流 / 母线电压，写入缓存、追加 CSV 行；
     * {@link #dashboardLog} 为 true 时同时把这一行发布到 Dashboard 遥测（键名与 CSV 列一致）。
     */
    private void sample(double t, int phase, double commandedPower) {
        if (motor == null || sampleCount >= MAX_SAMPLES) return;

        double velocity = motor.getVelocity();      // tick/s（带符号）
        int position = motor.getCurrentPosition();  // tick
        double current = readCurrentA();
        double vbus = readBusVoltage();

        timeArr[sampleCount] = t;
        velArr[sampleCount] = velocity;
        phaseArr[sampleCount] = phase;
        posArr[sampleCount] = position;
        sampleCount++;

        logger.log(String.format(Locale.US, "%.4f,%d,%.4f,%.2f,%d,%.3f,%.3f",
                t, phase, commandedPower, velocity, position, current, vbus));

        if (dashboardLog) {
            // 扁平键：与 tools/tuning/analyze_motor_curves.py 的列名一致
            telemetry.addData("t", t);
            telemetry.addData("phase", phase);
            telemetry.addData("power", commandedPower);
            telemetry.addData("velocity", velocity);
            telemetry.addData("position", position);
            telemetry.addData("current", current);
            telemetry.addData("vbus", vbus);
            telemetry.update();
        }
    }

    /** 由采样数据计算本次测试的指标（与 Python 端同口径）。 */
    private void computeResult(String name, double p) {
        if (sampleCount < 10) {
            lastMessage = "too few samples (" + sampleCount + ")";
            return;
        }

        // ---- 分段定位：加电段 [onIdx, powEnd)，断电段从 offIdx 开始 ----
        int onIdx = -1;
        int offIdx = -1;
        for (int i = 0; i < sampleCount; i++) {
            if (phaseArr[i] == 1 && onIdx < 0) onIdx = i;
            if (phaseArr[i] == 2 && offIdx < 0) offIdx = i;
        }
        if (onIdx < 0) {
            lastMessage = "no powered segment";
            return;
        }
        final int powEnd = (offIdx > onIdx) ? offIdx : sampleCount; // 不含

        // ---- 编码器是否给出运动信息：速度恒 0 时看位置是否变化 ----
        double vMaxAbs = 0;
        int posMin = Integer.MAX_VALUE;
        int posMax = Integer.MIN_VALUE;
        for (int i = onIdx; i < powEnd; i++) {
            vMaxAbs = Math.max(vMaxAbs, Math.abs(velArr[i]));
            posMin = Math.min(posMin, posArr[i]);
            posMax = Math.max(posMax, posArr[i]);
        }
        vMax = vMaxAbs;
        if (vMaxAbs < 1.0) {
            if (posMin == posMax) {
                lastMessage = "encoder gives no counts (check encoder wire) or motor did not spin";
            } else {
                lastMessage = "velocity reads ~0 while position changes — velocity estimate invalid";
            }
            return;
        }

        // ---- 稳态速度：满功率段末尾 steadyWindowSec 内的均值与标准差 ----
        final double tEnd = timeArr[powEnd - 1];
        final double win = Math.max(0.05, steadyWindowSec);
        final double winStart = tEnd - win;
        double sum = 0;
        double sum2 = 0;
        int n = 0;
        for (int i = onIdx; i < powEnd; i++) {
            if (timeArr[i] < winStart) continue;
            double v = Math.abs(velArr[i]);
            sum += v;
            sum2 += v * v;
            n++;
        }
        if (n == 0) {
            lastMessage = "no samples inside steady window";
            return;
        }
        vSteady = sum / n;
        steadySd = Math.sqrt(Math.max(0.0, sum2 / n - vSteady * vSteady));
        if (vSteady < 1.0) {
            lastMessage = "steady velocity is ~0; check power / encoder";
            return;
        }

        // ---- 起速时间：首次达到稳态 63.2% / 90% 的时刻（线性插值） ----
        tau63 = firstCrossing(powEnd, onIdx, 0.632 * vSteady);
        t90 = firstCrossing(powEnd, onIdx, 0.90 * vSteady);

        // ---- 制动：断电后速度首次降到 max(5%·vSteady, 1 tick/s) 所需时间 ----
        if (offIdx > onIdx) {
            final double stopThr = Math.max(0.05 * vSteady, 1.0);
            final double tOff = timeArr[offIdx];
            final double vAtOff = Math.abs(velArr[offIdx - 1]); // 断电前最后一个采样
            double vPrev = Math.abs(velArr[offIdx]);
            double tPrev = timeArr[offIdx];
            double tStop = Double.NaN;
            for (int i = offIdx; i < sampleCount; i++) {
                double v = Math.abs(velArr[i]);
                if (v <= stopThr) {
                    if (i == offIdx || vPrev - v < 1e-6) {
                        tStop = timeArr[i];
                    } else {
                        tStop = tPrev + (vPrev - stopThr) / (vPrev - v) * (timeArr[i] - tPrev);
                    }
                    break;
                }
                vPrev = v;
                tPrev = timeArr[i];
            }
            if (!Double.isNaN(tStop)) {
                tBrake = tStop - tOff;
                double dv = vAtOff - stopThr;
                if (tBrake > 1e-4 && dv > 0) decelAvg = dv / tBrake;
            }
        }

        hasResult = true;
        lastMessage = "";
        logger.log(String.format(Locale.US,
                "# RESULT motor=%s power=%.3f vSteady=%.2f vMax=%.2f tau63=%.4f t90=%.4f tBrake=%.4f decelAvg=%.2f steadySd=%.2f",
                name, p, vSteady, vMax, tau63, t90, tBrake, decelAvg, steadySd));
    }

    /**
     * 加电段内 |velocity| 首次达到 thr 的时刻（相对加电时刻，线性插值）。
     *
     * @return 相对时间 (s)；未达到返回 NaN
     */
    private double firstCrossing(int to, int from, double thr) {
        final double t0 = timeArr[from];
        int prev = -1;
        for (int i = from; i < to; i++) {
            double v = Math.abs(velArr[i]);
            if (v >= thr) {
                if (prev < 0) return timeArr[i] - t0;
                double vp = Math.abs(velArr[prev]);
                double dv = v - vp;
                if (dv < 1e-6) return timeArr[i] - t0;
                double tCross = timeArr[prev] + (thr - vp) / dv * (timeArr[i] - timeArr[prev]);
                return tCross - t0;
            }
            prev = i;
        }
        return Double.NaN;
    }

    /** 中止测试：立即断电、记录 ABORTED 并关闭 CSV。 */
    private void abortTest(String why) {
        stopMotorQuietly();
        lastMessage = why;
        logger.log("# ABORTED: " + why);
        logger.close();
    }

    /** 只把当前电机功率置 0，屏蔽异常（测试结束 / 中止时调用）。 */
    private void stopMotorQuietly() {
        if (motor == null) return;
        try {
            motor.setPower(0);
        } catch (RuntimeException ignored) {
        }
    }

    private double readCurrentA() {
        if (motor == null) return 0.0;
        try {
            return motor.getCurrent(CurrentUnit.AMPS);
        } catch (RuntimeException e) {
            return 0.0;
        }
    }

    private double readBusVoltage() {
        try {
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                return sensor.getVoltage();
            }
        } catch (RuntimeException ignored) {
        }
        return 0.0;
    }

    private static double clampPower(double p) {
        if (Double.isNaN(p)) return 0.0;
        return Math.max(-1.0, Math.min(1.0, p));
    }

    private void showResult() {
        telemetry.addData("motorName (Dashboard)", motorName);
        telemetry.addData("power / useBrake",
                String.format(Locale.US, "%.2f / %s", power, useBrake ? "BRAKE" : "FLOAT"));
        telemetry.addData("CSV", logger.getPath());
        if (lastMessage != null && !lastMessage.isEmpty()) {
            telemetry.addData("Message", lastMessage);
        }
        if (!hasResult) {
            telemetry.addLine("No valid result yet.");
            return;
        }
        telemetry.addData("vSteady (tick/s)", "%.2f", vSteady);
        telemetry.addData("vMax (tick/s)", "%.2f", vMax);
        telemetry.addData("tau63 / t90 (s)", "%.4f / %.4f", tau63, t90);
        telemetry.addData("tBrake (s) / decelAvg (tick/s^2)", "%.4f / %.2f", tBrake, decelAvg);
        telemetry.addData("steady std (tick/s)", "%.2f", steadySd);
    }
}
