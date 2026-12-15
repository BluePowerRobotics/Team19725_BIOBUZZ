package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Processors.Sensors.AnalogEncoder;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 单侧平转执行器：<b>舵机位置直写 + 绝对编码器判到位</b>。
 *
 * <p>每个实例对应一侧炮台（{@link Turret.Side#BIG} / {@link Turret.Side#SMALL}），
 * 各自持有 1 个舵机与 1 个绝对模拟编码器。目标平转角按静态标定参数换算成舵机位置
 * 直接下发（舵机内部完成位置保持），到位与否由编码器实测角判定。
 *
 * <p><b>换算约定</b>
 * <ul>
 *   <li>目标 → 舵机位置：{@code pos = servoZeroPos + targetYaw / servoRadPerPos}，
 *       再钳到 {@code [servoMinPos, servoMaxPos]}；</li>
 *   <li>编码器 → 实测角：{@code yaw = normalize(encoderDir · (encAngle − encoderZeroRad) / encoderRadPerYaw)}；</li>
 *   <li>到位误差：{@code error = normalize(targetYaw − measuredYaw)}（自然处理 ±π 环绕）。</li>
 * </ul>
 *
 * <p><b>硬件采样点</b>：只有 {@link #update(double)} 会调用 {@link AnalogEncoder#update()}
 * （每帧一次）。{@link #getMeasuredYaw()} 是"立即采样"的例外，仅供手动模式首帧初始化使用。
 *
 * <p><b>参数</b>：全部为 {@code @Config} 静态字段，在 FTC Dashboard 的
 * {@code YawController} 分组中实时可调；默认值中的传动比/零位均为占位值，必须用
 * {@code TurretPanCalibration} 实测后回填。
 */
@Config
public class YawController {

    // ==================== 设备名 ====================

    public static final String SERVO_BIG = "yawBig";
    public static final String SERVO_SMALL = "yawSmall";
    public static final String ENCODER_BIG = "encoderBig";
    public static final String ENCODER_SMALL = "encoderSmall";

    // ==================== 标定参数 ====================

    /** 大炮台：yaw = 0 时的舵机位置 */
    public static double bigServoZeroPos = 0.5;
    /** 小炮台：yaw = 0 时的舵机位置 */
    public static double smallServoZeroPos = 0.5;

    /** 大炮台：每 1.0 舵机位置对应的炮台转角 (rad，含方向符号) */
    public static double bigServoRadPerPos = Math.PI;
    /** 小炮台：每 1.0 舵机位置对应的炮台转角 (rad，含方向符号) */
    public static double smallServoRadPerPos = Math.PI;

    /** 大炮台：舵机允许位置区间（机械限位保护） */
    public static double bigServoMinPos = 0.0;
    public static double bigServoMaxPos = 1.0;
    /** 小炮台：舵机允许位置区间（机械限位保护） */
    public static double smallServoMinPos = 0.0;
    public static double smallServoMaxPos = 1.0;

    /** 大炮台：yaw = 0 时的编码器角度 (rad，[0, 2π)) */
    public static double bigEncoderZeroRad = 0.0;
    /** 小炮台：yaw = 0 时的编码器角度 (rad，[0, 2π)) */
    public static double smallEncoderZeroRad = 0.0;

    /**
     * 大炮台传动比：编码器转过角度 / 炮台实际转过角度。
     * 约束 {@code |ratio · 本侧 yawRange| ≤ π}，否则编码器单圈内出现多解。
     */
    public static double bigEncoderRadPerYaw = 1.0;
    /** 小炮台传动比，约束同 {@link #bigEncoderRadPerYaw} */
    public static double smallEncoderRadPerYaw = 1.0;

    /** 大炮台编码器方向（±1） */
    public static double bigEncoderDir = 1.0;
    /** 小炮台编码器方向（±1） */
    public static double smallEncoderDir = 1.0;

    /** 大炮台编码器标定电压（白：min/max） */
    public static double bigEncVoltMin = 0.014;
    public static double bigEncVoltMax = 3.239;
    /** 小炮台编码器标定电压（蓝：min/max） */
    public static double smallEncVoltMin = 0.013;
    public static double smallEncVoltMax = 3.236;

    /** {@link AnalogEncoder} 内置角度 EMA 系数 */
    public static double encoderAlpha = 0.8;

    /** 大炮台平转目标钳制范围 (rad)：目标会被钳制到 ±该值 */
    public static double bigYawRange = Math.PI / 2;
    /** 小炮台平转目标钳制范围 (rad)：两侧机械行程不同时可独立设置 */
    public static double smallYawRange = Math.PI / 2;

    /** 目标死区 (rad)：小于该变化不下发新舵机位置，抑制位姿噪声引起的舵机高频微动 */
    public static double targetDeadbandRad = 0.005;

    /** 到位判据容差 (rad)：|目标 − 编码器实测| ≤ 该值（默认约 1.7°） */
    public static double onTargetToleranceRad = 0.03;

    /** 到位消抖帧数：连续满足容差该帧数才判到位 */
    public static int onTargetFrames = 3;

    // ==================== 运行时状态 ====================

    private final Servo servo;
    private final AnalogInput analogInput;
    private final Telemetry telemetry;
    private final Turret.Side side;
    /** 遥测前缀（"Big " / "Small "），避免两个实例的键互相覆盖 */
    private final String prefix;

    /**
     * 编码器：电压标定与滤波系数在构造期固化，因此 Dashboard 改参后需要重建。
     * 见 {@link #refreshEncoderIfNeeded()}。
     */
    private AnalogEncoder encoder;
    /** 当前 encoder 生效的电压标定/滤波系数，用于检测 Dashboard 改参 */
    private double appliedVoltMin;
    private double appliedVoltMax;
    private double appliedAlpha;

    /** 最近一次下发的目标角 (rad，死区保持后) */
    private double targetYaw = 0;
    /** 最近一次写下的舵机位置 */
    private double servoPos = 0;
    /** 最近一次实测角 (rad) */
    private double measuredYaw = 0;
    /** 最近一次到位误差 (rad) */
    private double error = 0;
    /** 连续满足容差的帧数 */
    private int onTargetCount = 0;
    /** 最近一次到位判定 */
    private boolean onTarget = false;
    /** 是否已下发过目标（首帧必须写一次舵机位置） */
    private boolean targetValid = false;

    /**
     * @param hardwareMap 硬件映射
     * @param telemetry   遥测
     * @param side        该实例负责的炮台侧别
     */
    public YawController(HardwareMap hardwareMap, Telemetry telemetry, Turret.Side side) {
        this.telemetry = telemetry;
        this.side = (side != null) ? side : Turret.Side.BIG;
        this.prefix = (this.side == Turret.Side.BIG) ? "Big " : "Small ";
        this.servo = hardwareMap.get(Servo.class,
                (this.side == Turret.Side.BIG) ? SERVO_BIG : SERVO_SMALL);
        AnalogInput input = hardwareMap.get(AnalogInput.class,
                (this.side == Turret.Side.BIG) ? ENCODER_BIG : ENCODER_SMALL);
        this.analogInput = input;
        this.appliedVoltMin = encVoltMin();
        this.appliedVoltMax = encVoltMax();
        this.appliedAlpha = encoderAlpha;
        this.encoder = new AnalogEncoder(analogInput, appliedVoltMin, appliedVoltMax, appliedAlpha);
    }

    // ==================== 每帧更新 ====================

    /**
     * 每帧调用一次：下发目标舵机位置并采样编码器判定到位。
     *
     * @param targetRad 目标平转角 (rad，0 = 车头，逆时针为正)；非有限值直接停转
     * @return 编码器实测角是否已连续 {@link #onTargetFrames} 帧落在容差内
     */
    public boolean update(double targetRad) {
        if (!Double.isFinite(targetRad)) {
            stop();
            return false;
        }
        refreshEncoderIfNeeded();
        double clamped = clampAngle(targetRad, yawRange());

        // 目标死区：亚死区变化不刷新舵机位置，避免位姿噪声让舵机逐帧微动
        if (!targetValid || Math.abs(clamped - targetYaw) > targetDeadbandRad) {
            targetYaw = clamped;
            targetValid = true;
        }
        servoPos = clamp(servoZeroPos() + targetYaw / safeRadPerPos(), servoMinPos(), servoMaxPos());
        // 每帧写一次：舵机内部完成位置保持，重复写同一值不会产生动作
        servo.setPosition(servoPos);

        // 唯一硬件采样点：编码器每帧只在这里读一次
        measuredYaw = toYaw(encoder.update());
        error = Vector2D.normalizeAngle(targetYaw - measuredYaw);

        if (Math.abs(error) <= onTargetToleranceRad) {
            if (onTargetCount < Math.max(1, onTargetFrames)) {
                onTargetCount++;
            }
        } else {
            onTargetCount = 0;
        }
        onTarget = onTargetCount >= Math.max(1, onTargetFrames);
        return onTarget;
    }

    /**
     * 停止输出：只清到位计数与误差状态，<b>不向舵机写位置</b>（舵机保持最后指令）。
     * 需要回正时先 {@code update(0)} / {@code Turret.updateStow()} 再 stop。
     */
    public void stop() {
        onTargetCount = 0;
        onTarget = false;
        error = 0;
        targetValid = false;
    }

    // ==================== 读取 ====================

    /** @return 最近一次下发的目标角 (rad，已钳制) */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次 update() 采到的实测角 (rad) */
    public double getCurrentYaw() {
        return measuredYaw;
    }

    /**
     * 立即采样一次编码器并返回实测角 (rad)。
     * <b>仅</b>供手动模式首帧初始化使用（与"硬件只在 update 内采样"的约定相比是刻意例外）。
     */
    public double getMeasuredYaw() {
        refreshEncoderIfNeeded();
        return toYaw(encoder.update());
    }

    /** @return 本侧平转目标钳制范围 (rad，正值)；供上层做"是否超出机械行程"的判定 */
    public double getYawRange() {
        return yawRange();
    }

    /** @return 最近一次到位误差 (rad，已归一化到 (-π, π]) */
    public double getError() {
        return error;
    }

    /** @return 最近一次下发的舵机位置 */
    public double getServoPos() {
        return servoPos;
    }

    /** @return 最近一次 update() 采到的编码器角度 (rad，[0, 2π)) */
    public double getEncoderAngle() {
        return encoder.getAngle();
    }

    /** @return 本实例负责的炮台侧别 */
    public Turret.Side getSide() {
        return side;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return onTarget;
    }

    // ==================== 遥测 ====================

    /** 输出遥测（调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        telemetry.addData(prefix + "Yaw target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData(prefix + "Yaw current (deg)", "%.1f", Math.toDegrees(measuredYaw));
        telemetry.addData(prefix + "Yaw error (deg)", "%.1f", Math.toDegrees(error));
        telemetry.addData(prefix + "Yaw on target", onTarget);
        telemetry.addData(prefix + "Yaw servo pos", "%.4f", servoPos);
        telemetry.addData(prefix + "Yaw encoder (deg)", "%.1f", Math.toDegrees(encoder.getAngle()));
    }

    // ==================== 内部换算 ====================

    private double servoZeroPos() {
        return (side == Turret.Side.BIG) ? bigServoZeroPos : smallServoZeroPos;
    }

    /** @return 本侧平转钳制范围 (rad，取绝对值，负值误配时行为仍确定) */
    private double yawRange() {
        return Math.abs((side == Turret.Side.BIG) ? bigYawRange : smallYawRange);
    }

    /**
     * Dashboard 改 {@code bigEncVoltMin/Max}、{@code smallEncVoltMin/Max} 或 {@code encoderAlpha}
     * 后重建 {@link AnalogEncoder}（这些值在构造期被固化，不重建则不生效）。
     * 仅在参数真正变化时重建，重建会重置编码器的 EMA 滤波状态。
     */
    private void refreshEncoderIfNeeded() {
        double voltMin = encVoltMin();
        double voltMax = encVoltMax();
        if (voltMin == appliedVoltMin && voltMax == appliedVoltMax && encoderAlpha == appliedAlpha) {
            return;
        }
        appliedVoltMin = voltMin;
        appliedVoltMax = voltMax;
        appliedAlpha = encoderAlpha;
        encoder = new AnalogEncoder(analogInput, appliedVoltMin, appliedVoltMax, appliedAlpha);
    }

    private double servoMinPos() {
        return (side == Turret.Side.BIG) ? bigServoMinPos : smallServoMinPos;
    }

    private double servoMaxPos() {
        return (side == Turret.Side.BIG) ? bigServoMaxPos : smallServoMaxPos;
    }

    /** @return 每舵机位置对应的转角；非法（0 / 非有限）时按 1.0 保护，避免除零 */
    private double safeRadPerPos() {
        double radPerPos = (side == Turret.Side.BIG) ? bigServoRadPerPos : smallServoRadPerPos;
        if (!Double.isFinite(radPerPos) || Math.abs(radPerPos) < 1e-9) {
            return 1.0;
        }
        return radPerPos;
    }

    private double encVoltMin() {
        return (side == Turret.Side.BIG) ? bigEncVoltMin : smallEncVoltMin;
    }

    private double encVoltMax() {
        return (side == Turret.Side.BIG) ? bigEncVoltMax : smallEncVoltMax;
    }

    private double encoderZeroRad() {
        return (side == Turret.Side.BIG) ? bigEncoderZeroRad : smallEncoderZeroRad;
    }

    private double encoderDir() {
        return (side == Turret.Side.BIG) ? bigEncoderDir : smallEncoderDir;
    }

    /** @return 编码器角度 → 炮台实测角 (rad)；传动比为 0 时按 1.0 保护 */
    private double toYaw(double encAngleRad) {
        double ratio = (side == Turret.Side.BIG) ? bigEncoderRadPerYaw : smallEncoderRadPerYaw;
        if (!Double.isFinite(ratio) || Math.abs(ratio) < 1e-9) {
            ratio = 1.0;
        }
        return Vector2D.normalizeAngle(encoderDir() * (encAngleRad - encoderZeroRad()) / ratio);
    }

    private static double clamp(double v, double lo, double hi) {
        double low = Math.min(lo, hi);
        double high = Math.max(lo, hi);
        return Math.max(low, Math.min(high, v));
    }

    /** 饱和钳制到 ±range（不做 2π 折返：硬限位行程内表示唯一） */
    private static double clampAngle(double angle, double range) {
        double r = Math.abs(range);
        return Math.max(-r, Math.min(r, angle));
    }
}
