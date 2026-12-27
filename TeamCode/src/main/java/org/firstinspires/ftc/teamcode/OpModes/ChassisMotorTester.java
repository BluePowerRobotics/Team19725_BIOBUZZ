package org.firstinspires.ftc.teamcode.OpModes;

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

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 底盘四电机机械状态测试：<b>单个电机满占空比起速 → 撤电惯性滑行 → 停止</b>，
 * 测量起速时间、最大转速、撤电后的停止时间。
 *
 * <p><b>操作</b>：Start 后电机不动，按十字键启动对应电机的测试（测试进行中再次按键无效）：
 * <ul>
 *   <li>十字键上 → 前左 fL</li>
 *   <li>十字键下 → 前右 fR</li>
 *   <li>十字键左 → 后左 bL</li>
 *   <li>十字键右 → 后右 bR</li>
 *   <li>X → 中止当前测试 / 全部电机断电</li>
 * </ul>
 * 测试开始后立刻把该电机占空比设为 {@link #testDuty}（默认 1.0），持续 {@link #spinUpSec} 秒，
 * 然后撤电（占空比 0，零功率行为默认 BRAKE = 制动），直到转速低于 {@link #stopVelocity}
 * 或超过 {@link #coastMaxSec} 秒，自动结束并打印本次汇总。之后可继续按方向键测下一个电机。
 *
 * <p><b>数据输出</b>：全部通过 telemetry 打出（不落自定义 CSV 文件），由 FTC Dashboard 自带
 * Logging 记录。注意：Driver Station 的显示清理只作用在 Driver Station 遥测上，<b>不能</b>调用
 * 外层 MultipleTelemetry 的 {@code clear()}——Dashboard 的 Telemetry.clear() 会清空其待发队列，
 * 导致每个发送周期只剩最后一帧（默认 100ms 一帧 ≈ 10Hz）。这里同时把 Dashboard 发送间隔
 * 设为 20ms。测试进行中每 {@link #logPeriodMs} 毫秒发布一组<b>扁平数值键</b>，导出 CSV
 * 后列名即这些键（时间列由 Dashboard 自己加）：{@code chassisMotor run, phase, motor, t, duty,
 * velocity, position, current, voltage}。测试结束时最后一帧额外带汇总键
 * {@code chassisMotor maxV, tRise, tStop, cutT}。列含义：
 * <ul>
 *   <li>{@code chassisMotor run}：测试序号，每按一次方向键加 1</li>
 *   <li>{@code chassisMotor phase}：1 = 满占空比起速段，2 = 撤电滑行段</li>
 *   <li>{@code chassisMotor motor}：fL / fR / bL / bR</li>
 *   <li>{@code chassisMotor t}：本次测试内的相对时间 (s)，起速段从 0 开始，撤电后继续累计</li>
 *   <li>{@code chassisMotor duty}：指令占空比（1.0 = 满占空比，0.0 = 已撤电）</li>
 *   <li>{@code chassisMotor velocity}：编码器转速 (tick/s)，带符号，取正值方向与驱动一致</li>
 *   <li>{@code chassisMotor position}：编码器位置 (tick)</li>
 *   <li>{@code chassisMotor current}：电机电流 (A)</li>
 *   <li>{@code chassisMotor voltage}：母线电压 (V)</li>
 *   <li>{@code chassisMotor maxV}：起速段内 |velocity| 的最大值 (tick/s)</li>
 *   <li>{@code chassisMotor tRise}：起速段内首次达到 {@code riseFrac × maxV} 的时刻 (s，线性插值)</li>
 *   <li>{@code chassisMotor tStop}：撤电到 |velocity| ≤ {@code stopVelocity} 的用时 (s；超时未停则为 NaN)</li>
 *   <li>{@code chassisMotor cutT}：撤电时刻的相对时间 (s)</li>
 * </ul>
 *
 * <p>注意：测试时请把底盘架空（或卸下轮子接触），避免满占空比驱动导致车辆冲出；
 * 默认 BRAKE 测的是<b>撤电制动</b>停止时间；如需自由滑行停止时间，可把
 * {@link #brakeWhenPowerZero} 设为 false（下一次测试生效）。
 */
@Config
@Disabled
@TeleOp(name = "ChassisMotorTester", group = "Tests")
public class ChassisMotorTester extends LinearOpMode {

    // -------------------- Dashboard 可调参数 --------------------

    /** 前左电机在 Robot Config 里的设备名 */
    public static String frontLeftName = "fL";

    /** 前右电机在 Robot Config 里的设备名 */
    public static String frontRightName = "fR";

    /** 后左电机在 Robot Config 里的设备名 */
    public static String backLeftName = "bL";

    /** 后右电机在 Robot Config 里的设备名 */
    public static String backRightName = "bR";

    /** 起速段施加的占空比（默认 1.0 = 满占空比；范围 -1~1） */
    public static double testDuty = 1.0;

    /** 起速段持续时间 (s)：满占空比驱动到该时刻后撤电 */
    public static double spinUpSec = 3.0;

    /** 撤电后滑行阶段最长记录时间 (s) */
    public static double coastMaxSec = 15.0;

    /** 判定“已停止”的转速阈值 (tick/s) */
    public static double stopVelocity = 20.0;

    /** 起速时间定义：达到起速段最大转速的该比例 */
    public static double riseFrac = 0.90;

    /** 撤电后的零功率行为：true = BRAKE（制动，默认），false = FLOAT（惯性滑行） */
    public static boolean brakeWhenPowerZero = true;

    /** 数值遥测的发布周期 (ms) */
    public static long logPeriodMs = 20;

    // -------------------- 常量 --------------------

    private static final int PHASE_IDLE = 0;
    private static final int PHASE_SPIN_UP = 1;
    private static final int PHASE_COAST = 2;

    private static final String K_RUN = "chassisMotor run";
    private static final String K_PHASE = "chassisMotor phase";
    private static final String K_MOTOR = "chassisMotor motor";
    private static final String K_T = "chassisMotor t";
    private static final String K_DUTY = "chassisMotor duty";
    private static final String K_VELOCITY = "chassisMotor velocity";
    private static final String K_POSITION = "chassisMotor position";
    private static final String K_CURRENT = "chassisMotor current";
    private static final String K_VOLTAGE = "chassisMotor voltage";
    private static final String K_SUM_MAXV = "chassisMotor maxV";
    private static final String K_SUM_TRISE = "chassisMotor tRise";
    private static final String K_SUM_TSTOP = "chassisMotor tStop";
    private static final String K_SUM_TCUT = "chassisMotor cutT";

    // -------------------- 状态 --------------------

    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final String[] motorNames = new String[4];

    /** 原始 Driver Station 遥测；只对它做 clear，避免清空 Dashboard 的待发队列 */
    private Telemetry driverStationTelemetry;

    /** 单调时钟：Start 后归零 */
    private final ElapsedTime runTimer = new ElapsedTime();

    /** 起速段的 (t, |velocity|) 样本，用于 tRise 插值 */
    private final List<double[]> spinUpSamples = new ArrayList<>();

    private int activeMotor = -1;
    private int runId = 0;
    private int phase = PHASE_IDLE;

    /** 本次测试开始时的 runTimer (s) */
    private double testStartSec = 0;

    /** 撤电时的 runTimer (s) */
    private double cutSec = Double.NaN;

    /** 上次发布数据时的 runTimer (s)，<0 表示下一帧强制发布 */
    private double lastLogSec = -1;

    /** 本次测试实际施加的占空比 */
    private double activeDuty = 1.0;

    /** 起速段内 |velocity| 最大值 (tick/s) */
    private double maxVelocity = 0;

    /** 上次测试的汇总文字（空闲时显示） */
    private String lastSummary = "";

    /** 上次刷新空闲说明的 runTimer (s) */
    private double lastUiSec = -1;

    @Override
    public void runOpMode() throws InterruptedException {
        driverStationTelemetry = telemetry;
        FtcDashboard dashboard = FtcDashboard.getInstance();
        // 默认 100ms 批量发送；这里缩短到 20ms，让实时曲线与 Logging 的到达延迟更小
        dashboard.setTelemetryTransmissionInterval(20);
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        String[] names = {frontLeftName, frontRightName, backLeftName, backRightName};
        for (int i = 0; i < 4; i++) {
            motorNames[i] = names[i];
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, names[i]);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            motors[i] = m;
        }

        showIdleInfo();
        telemetry.update();

        waitForStart();
        runTimer.reset();

        try {
            while (opModeIsActive()) {
                double now = runTimer.seconds();
                boolean needUpdate = false;

                if (gamepad1.xWasPressed()) {
                    abortTest(now);
                    needUpdate = true;
                }

                if (phase == PHASE_IDLE) {
                    int selected = selectedMotor();
                    if (selected >= 0) {
                        startTest(selected, now);
                        needUpdate = true;
                    } else if (now - lastUiSec >= 0.25) {
                        showIdleInfo();
                        needUpdate = true;
                    }
                } else {
                    needUpdate |= updateActive(now);
                }

                if (needUpdate) {
                    lastUiSec = now;
                    telemetry.update();
                }
            }
        } finally {
            stopAllMotors();
        }
    }

    /** 读取十字键上升沿，返回电机下标；没按返回 -1。Up=fL, Down=fR, Left=bL, Right=bR */
    private int selectedMotor() {
        if (gamepad1.dpadUpWasPressed()) {
            return 0;
        }
        if (gamepad1.dpadDownWasPressed()) {
            return 1;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            return 2;
        }
        if (gamepad1.dpadRightWasPressed()) {
            return 3;
        }
        return -1;
    }

    /** 开始测试某个电机：立即施加占空比并发布第一帧 */
    private void startTest(int index, double now) {
        activeMotor = index;
        runId++;
        phase = PHASE_SPIN_UP;
        testStartSec = now;
        cutSec = Double.NaN;
        maxVelocity = 0;
        activeDuty = clamp(testDuty, -1.0, 1.0);
        spinUpSamples.clear();

        DcMotorEx m = motors[index];
        m.setZeroPowerBehavior(brakeWhenPowerZero ? DcMotor.ZeroPowerBehavior.BRAKE
                : DcMotor.ZeroPowerBehavior.FLOAT);
        m.setPower(activeDuty);

        lastLogSec = -1;
        publishSample(PHASE_SPIN_UP, 0.0, m.getVelocity(), activeDuty);
        lastLogSec = now;
    }

    /** 推进当前测试；返回是否需要 telemetry.update() */
    private boolean updateActive(double now) {
        DcMotorEx m = motors[activeMotor];
        double t = now - testStartSec;
        double velocity = m.getVelocity();
        boolean forceLog = lastLogSec < 0 || (now - lastLogSec) * 1000.0 >= logPeriodMs;
        boolean updated = false;

        if (phase == PHASE_SPIN_UP) {
            double speed = Math.abs(velocity);
            if (speed > maxVelocity) {
                maxVelocity = speed;
            }
            spinUpSamples.add(new double[]{t, speed});

            boolean cut = t >= spinUpSec;
            if (forceLog || cut) {
                publishSample(PHASE_SPIN_UP, t, velocity, activeDuty);
                lastLogSec = now;
                updated = true;
            }
            if (cut) {
                m.setPower(0);
                cutSec = now;
                phase = PHASE_COAST;
                lastLogSec = -1; // 下一帧立刻发布第一个滑行样本
            }
        } else if (phase == PHASE_COAST) {
            boolean stopped = Math.abs(velocity) <= stopVelocity;
            boolean timedOut = now - cutSec >= coastMaxSec;
            if (forceLog || stopped || timedOut) {
                publishSample(PHASE_COAST, t, velocity, 0.0);
                lastLogSec = now;
                updated = true;
            }
            if (stopped || timedOut) {
                finishTest(now, stopped);
                updated = true;
            }
        }
        return updated;
    }

    /** 滑行结束：在同一帧追加汇总键并回到空闲 */
    private void finishTest(double now, boolean stopped) {
        int index = activeMotor;
        double tRise = computeRiseTime(spinUpSamples, maxVelocity, riseFrac);
        double tCut = cutSec - testStartSec;
        double tStop = stopped ? now - cutSec : Double.NaN;

        telemetry.addData(K_SUM_MAXV, "%.2f", maxVelocity);
        telemetry.addData(K_SUM_TRISE, "%.4f", tRise);
        telemetry.addData(K_SUM_TSTOP, "%.4f", tStop);
        telemetry.addData(K_SUM_TCUT, "%.4f", tCut);

        lastSummary = String.format(Locale.US,
                "Run #%d %s: maxV=%.0f tick/s, tRise(%.0f%%)=%.3f s, tStop=%s",
                runId, motorNames[index], maxVelocity, riseFrac * 100.0, tRise,
                stopped ? String.format(Locale.US, "%.3f s", tStop) : "not stopped (timeout)");

        phase = PHASE_IDLE;
        activeMotor = -1;
        lastLogSec = -1;
    }

    /** 中止当前测试并断电 */
    private void abortTest(double now) {
        boolean wasActive = phase != PHASE_IDLE;
        stopAllMotors();
        if (wasActive) {
            lastSummary = String.format(Locale.US, "Run #%d aborted", runId);
        }
        phase = PHASE_IDLE;
        activeMotor = -1;
        lastLogSec = -1;
        showIdleInfo();
        lastUiSec = now;
    }

    /** 发布一帧扁平数值遥测（列名即键名） */
    private void publishSample(int phaseValue, double t, double velocity, double duty) {
        DcMotorEx m = motors[activeMotor];
        // 只清 Driver Station 显示；Dashboard 的每个 Telemetry.update() 本来就是新包
        driverStationTelemetry.clear();
        telemetry.addData(K_RUN, runId);
        telemetry.addData(K_PHASE, phaseValue);
        telemetry.addData(K_MOTOR, motorNames[activeMotor]);
        telemetry.addData(K_T, "%.4f", t);
        telemetry.addData(K_DUTY, "%.4f", duty);
        telemetry.addData(K_VELOCITY, "%.2f", velocity);
        telemetry.addData(K_POSITION, m.getCurrentPosition());
        telemetry.addData(K_CURRENT, "%.3f", m.getCurrent(CurrentUnit.AMPS));
        telemetry.addData(K_VOLTAGE, "%.3f", getBusVoltage());
    }

    /** 空闲时显示操作说明与上次汇总 */
    private void showIdleInfo() {
        driverStationTelemetry.clear();
        telemetry.addLine("=== ChassisMotorTester ===");
        telemetry.addLine("D-pad Up: fL | Down: fR | Left: bL | Right: bR | X: abort / stop all");
        telemetry.addLine(String.format(Locale.US,
                "duty=%.2f spinUp=%.2fs coastMax=%.1fs stopVel=%.0f tick/s rise=%.0f%% %s",
                testDuty, spinUpSec, coastMaxSec, stopVelocity, riseFrac * 100.0,
                brakeWhenPowerZero ? "BRAKE" : "FLOAT"));
        telemetry.addLine("Record with Dashboard Logging (keys: chassisMotor ...)");
        telemetry.addLine(lastSummary.isEmpty()
                ? "Ready: press a D-pad direction to start a motor test."
                : lastSummary);
    }

    /** 起速时间：起速段样本中首次达到 frac×maxVelocity 的时刻（线性插值） */
    private static double computeRiseTime(List<double[]> samples, double maxVelocity, double frac) {
        if (samples.isEmpty() || maxVelocity <= 0) {
            return Double.NaN;
        }
        double target = maxVelocity * frac;
        double tPrev = samples.get(0)[0];
        double vPrev = samples.get(0)[1];
        if (vPrev >= target) {
            return tPrev;
        }
        for (int i = 1; i < samples.size(); i++) {
            double t = samples.get(i)[0];
            double v = samples.get(i)[1];
            if (v >= target) {
                double dv = v - vPrev;
                if (dv <= 1e-9) {
                    return t;
                }
                return tPrev + (target - vPrev) / dv * (t - tPrev);
            }
            tPrev = t;
            vPrev = v;
        }
        return Double.NaN;
    }

    /** 所有电机断电 */
    private void stopAllMotors() {
        for (DcMotorEx m : motors) {
            if (m != null) {
                m.setPower(0);
            }
        }
    }

    /** 母线电压：取所有电压传感器中的最小正值；没有则 NaN */
    private double getBusVoltage() {
        double min = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0 && (Double.isNaN(min) || v < min)) {
                min = v;
            }
        }
        return min;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
