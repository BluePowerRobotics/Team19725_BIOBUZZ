package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utility.PID.PIDSVAController;
import org.firstinspires.ftc.teamcode.utility.PID.SlotConfig;

/**
 * 平转执行层：把「目标平转角」换算成编码器 tick，用 PIDSVA 做位置闭环并直接驱动平转电机。
 *
 * <p><b>职责</b>：只认目标角与反馈，不做任何瞄准解算（门方位、射程、折返抑制在
 * {@link YawController} / {@code Turret} 完成）。上层每帧调用一次 {@link #update(double, double)}，
 * 向下推进电机、向上返回「是否到位」。
 *
 * <p><b>角度约定</b>：yaw = 0 表示两个发射器朝向车头方向，逆时针为正
 * （与 {@code FTC_Format.md} 的相对坐标系一致）。
 *
 * <p><b>电机方向</b>：由 {@link #motorReversed} 选择。它同时翻转功率与编码器读数，用来保证
 * "正功率 → tick 增加"——这是位置环稳定的前提（反之 P 环变成正反馈，输出会打满）。
 * {@link #tickPerRad} 只描述"tick → yaw"的映射（含符号），<b>不能</b>替代方向开关。
 *
 * <p><b>零位标定</b>：{@link #yawZeroTicks} 为"机械上 yaw = 0 时"的编码器读数，
 * 必须实机标定；{@link #tickPerRad} 同样需要标定（转动已知角度，读编码器增量）。
 */
@Config
public class YawControl {

    /** 平转电机设备名 */
    private static final String MOTOR_NAME = "yawMotor";

    // ==================== 超参数 (FTC Dashboard 实时生效) ====================

    /** 每个弧度对应的电机 tick 变化量（tick → yaw 的映射，含符号），需实机标定 */
    public static double tickPerRad = 1000.0;

    /**
     * 方向开关：置 true 时对调电机功率与编码器方向，保证"正功率 → tick 增加"。
     * 只在构造时下发，Dashboard 改动后需重新初始化 opmode 才生效。
     */
    public static boolean motorReversed = false;

    /** yaw = 0（朝车头）时的编码器读数，需实机标定 */
    public static double yawZeroTicks = 0.0;

    /** 位置环 P 增益（输出为功率，误差为 tick） */
    public static double kP = 0.005;
    /** 位置环 I 增益 */
    public static double kI = 0.0;
    /** 位置环 D 增益 */
    public static double kD = 0.0;
    /** 静态摩擦前馈系数 */
    public static double kS = 0.05;
    /** 速度前馈系数，量纲为 (功率)/(tick/s) */
    public static double kV = 0.0002;
    /** 加速度前馈系数（当前按 0 加速度使用） */
    public static double kA = 0.0;

    /** 积分上限（防积分饱和） */
    public static double maxI = 1.0;
    /** I 分离阈值 (tick)：误差小于该值才累加积分 */
    public static double iZone = 200.0;

    /** 输出下限（功率） */
    public static double outputMin = -1.0;
    /** 输出上限（功率） */
    public static double outputMax = 1.0;

    /** 到位判据：位置容差（弧度），供"能否发射"判断使用 */
    public static double onTargetTolerance = 0.02;
    /** 到位判据：平转角速度容差 (rad/s)，超过则该帧不算到位 */
    public static double onTargetRateTolerance = 0.15;
    /** 到位判据：位置与角速度容差需连续满足的帧数（去抖，防止高速扫过时单帧误判到位） */
    public static int onTargetFrames = 3;

    /**
     * 目标死区（编码器 tick）：新目标与此前<b>已下发</b>的目标之差小于该值时，不重下 setpoint。
     *
     * <p>自动瞄准下目标由位姿逐帧重算，定位噪声会让 setpoint 每帧抖动 1~5 tick；
     * PIDSVA 的参考速度取 {@code (setpoint − previousSetpoint)/dt}，抖动会被前馈放大成
     * 逐帧正负交替的占空比（炮台静止时嗡嗡抖）。死区把"没在动的目标"变成严格常量，
     * {@code refVelocity ≡ 0}，抖动从源头消失。
     *
     * <p>必须远小于 {@link #onTargetTolerance}；设 0 可关闭死区。
     */
    public static double targetDeadbandTicks = 2.0;

    // ==================== 运行时状态 ====================

    /** 平转电机（私有：所有输出都必须经过本类的闭环） */
    private final DcMotorEx motor;

    private final Telemetry telemetry;
    /** 复用同一个 slot：每帧用 withXxx 刷新参数后 resetSlot（见 SlotConfig 类注释） */
    private final PIDSVAController controller = new PIDSVAController();
    private final SlotConfig slot = new SlotConfig();

    /** 上一次 update 的时间戳 (秒) */
    private double lastTime;

    /** 最近一次下发的功率（供遥测） */
    private double power = 0;
    /** 最近一次计算的到位标志 */
    private boolean onTarget = false;

    /** 最近一次 update() 采到的编码器读数 (tick)，供读取与遥测复用 */
    private double cachedTicks = 0;
    /** 最近一次 update() 采到的目标编码器读数 (tick)，供遥测复用 */
    private double cachedTargetTicks = 0;
    /**
     * 已下发（latch）的目标 tick：只在目标变化超过 {@link #targetDeadbandTicks} 时更新。
     * NaN = 尚未建立，本帧直接采用请求值。
     */
    private double heldTargetTicks = Double.NaN;
    /** 上一次 update() 采到的编码器读数 (tick)，用于差分出平转角速度；NaN = 尚无历史 */
    private double lastTicks = Double.NaN;
    /** 最近一次 update() 采到的平转角速度 (rad/s)，供遥测复用 */
    private double cachedYawRate = 0;
    /** 连续满足位置与角速度容差的帧数（到位去抖计数） */
    private int onTargetCount = 0;

    public YawControl(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        // 软件位置闭环：setPower 直接控制功率，编码器仍可读位置
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // 位置保持需要刹车，避免断电后炮台自由转动
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // 方向开关：保证"正功率 → tick 增加"（位置环稳定的前提）
        motor.setDirection(motorReversed
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        controller.withSlot0(new SlotConfig()
                .withKP(kP).withKI(kI).withKD(kD)
                .withMaxI(maxI).withIZone(iZone)
                .withKS(kS).withKV(kV).withKA(kA)
                .withOutputLimits(outputMin, outputMax));

        lastTime = seconds();
    }

    /**
     * 每帧调用一次：目标角 → 目标 tick（含死区），采样编码器，跑 PIDSVA 并驱动电机。
     *
     * @param targetYawRad     目标平转角（弧度，已由上层钳制/抑制）；非有限值时停转
     * @param externalErrorRad 上层解算带来的附加指向残差（弧度，如折返抑制残差），
     *                         超过 {@link #onTargetTolerance} 时不算到位；无则传 0
     * @return 平转机构是否已到达目标角度：位置误差与附加残差均在
     *         {@link #onTargetTolerance} 内、角速度小于 {@link #onTargetRateTolerance}，
     *         且连续保持 {@link #onTargetFrames} 帧
     */
    public boolean update(double targetYawRad, double externalErrorRad) {
        double currentTime = seconds();
        double dt = currentTime - lastTime;
        lastTime = currentTime;
        // 首帧或长时间停顿后 dt 异常，用标称循环周期兜底，避免微分项发散
        if (dt <= 0 || dt > 1.0) {
            dt = 0.02;
        }

        // 非有限目标（如解算异常）直接停转，避免 NaN 传入 PID 与电机
        if (!Double.isFinite(targetYawRad)) {
            stop();
            return false;
        }

        // 目标死区：请求值相对"已下发值"变化不足 targetDeadbandTicks 时不重下 setpoint
        double requestedTicks = yawZeroTicks + targetYawRad * tickPerRad;
        if (Double.isNaN(heldTargetTicks)
                || Math.abs(requestedTicks - heldTargetTicks) >= targetDeadbandTicks) {
            heldTargetTicks = requestedTicks;
        }
        double targetTicks = heldTargetTicks;
        // 本帧唯一的硬件采样点：编码器只读一次，getter 与遥测复用缓存
        double currentTicks = motor.getCurrentPosition();
        cachedTicks = currentTicks;
        cachedTargetTicks = targetTicks;

        estimateRate(currentTicks, dt);

        // 每帧刷新参数，使 Dashboard 上的改动即时生效
        slot.withKP(kP).withKI(kI).withKD(kD)
                .withMaxI(maxI).withIZone(iZone)
                .withKS(kS).withKV(kV).withKA(kA)
                .withOutputLimits(outputMin, outputMax);
        controller.resetSlot(slot);

        // PIDSVA 位置闭环：SVA 前馈的参考速度/加速度由控制器内部按 setpoint 变化率推导
        power = controller.calculate(targetTicks, currentTicks, dt, false);
        motor.setPower(power);

        return evaluateOnTarget(targetTicks, currentTicks, dt, externalErrorRad);
    }

    /** 由编码器差分估算角速度，写入 {@link #cachedYawRate}（符号随 tickPerRad 自动正确） */
    private void estimateRate(double currentTicks, double dt) {
        double tickRate = Double.isNaN(lastTicks) ? 0.0 : (currentTicks - lastTicks) / dt;
        lastTicks = currentTicks;
        cachedYawRate = (Math.abs(tickPerRad) > 1e-9) ? tickRate / tickPerRad : 0.0;
    }

    /**
     * 到位判据：位置误差在容差内、附加残差不超过容差、角速度足够小，
     * 且连续保持 {@code onTargetFrames} 帧（仅判单帧时，高速扫过目标会在容差带内
     * 瞬时判为到位，导致带偏发射）。
     *
     * @return 本帧是否判定到位
     */
    private boolean evaluateOnTarget(double targetTicks, double currentTicks, double dt,
                                     double externalErrorRad) {
        boolean positionOk =
                Math.abs(targetTicks - currentTicks) < onTargetTolerance * Math.abs(tickPerRad)
                && externalErrorRad <= onTargetTolerance;
        // 角速度判据下限：单个编码器 tick 折算到当前帧长的角速度的 3 倍。
        // 否则 tickPerRad 较小时，量化噪声本身（1~2 tick/帧）就会让判据永远不满足。
        double tickRad = (Math.abs(tickPerRad) > 1e-9) ? 1.0 / Math.abs(tickPerRad) : 0.0;
        double rateTolerance = Math.max(onTargetRateTolerance, 3.0 * tickRad / dt);
        boolean rateOk = Math.abs(cachedYawRate) < rateTolerance;
        if (positionOk && rateOk) {
            if (onTargetCount < onTargetFrames) {
                onTargetCount++;
            }
        } else {
            onTargetCount = 0;
        }
        onTarget = onTargetCount >= onTargetFrames;
        return onTarget;
    }

    /** 停止平转（功率归零并复位控制器状态），不改变机械位置 */
    public void stop() {
        motor.setPower(0);
        power = 0;
        onTarget = false;
        onTargetCount = 0;
        lastTicks = Double.NaN;
        cachedYawRate = 0;
        // 死区用的已下发目标一并作废：下次 update() 重新用当帧请求值建立基准，
        // 否则 stop→重启后目标若与旧值相差不足死区，会被一直卡在旧目标上
        heldTargetTicks = Double.NaN;
        controller.reset();
    }

    // ==================== 读取 ====================

    /** @return 最近一次 update() 采到的平转角（弧度，已扣除零位） */
    public double getCurrentYaw() {
        return (cachedTicks - yawZeroTicks) / tickPerRad;
    }

    /**
     * 实时读取平转角（弧度，已扣除零位）：直接读编码器，不依赖本帧 {@code update()}。
     * 用于手动模式首帧初始化，此时缓存值尚未建立。
     *
     * @return 实测平转角；{@code tickPerRad} 未标定（≈0）时返回 0
     */
    public double getMeasuredYaw() {
        if (Math.abs(tickPerRad) < 1e-9) {
            return 0.0;
        }
        return (motor.getCurrentPosition() - yawZeroTicks) / tickPerRad;
    }

    /** @return 最近一次 update() 采到的编码器读数 (tick) */
    public double getTicks() {
        return cachedTicks;
    }

    /** @return 最近一次已下发的目标编码器读数 (tick) */
    public double getTargetTicks() {
        return cachedTargetTicks;
    }

    /** @return 最近一次 update() 采到的平转角速度 (rad/s) */
    public double getYawRate() {
        return cachedYawRate;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return onTarget;
    }

    /** @return 最近一次下发的功率 */
    public double getPower() {
        return power;
    }

    /** 输出遥测（只读 update() 缓存，调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        telemetry.addData("Yaw current (deg)", "%.1f", Math.toDegrees(getCurrentYaw()));
        telemetry.addData("Yaw rate (rad/s)", "%.2f", cachedYawRate);
        telemetry.addData("Yaw power", "%.3f", power);
        telemetry.addData("Yaw on target", onTarget);
        telemetry.addData("Yaw ticks", "%.0f / %.0f", cachedTicks, cachedTargetTicks);
    }
}
