package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 平转机构控制器（单侧）：舵机位置直写 + 舵机行程时间开环位置估计。
 *
 * <p><b>角度约定</b>：yaw = 0 表示炮台朝向车头方向，逆时针为正。目标会被钳制到
 * ±{@link #yawRange} 内，避免撞机械限位。
 *
 * <p><b>机械标定（默认值）</b>：舵机位置 0 → 1 时炮台由 +67.5° 转到 −67.5°；
 * 行程中点（舵机 0.5）对应炮台 0°。
 *
 * <p><b>换算</b>：
 * <ul>
 *   <li>目标角度 → 舵机位置：{@code rawPos = servoZeroPos + targetYaw / servoRadPerPos}，
 *       再钳到 {@code [servoMinPos, servoMaxPos]}；</li>
 *   <li>估计实际角度：{@code estimatedYaw = (estimatedPos - servoZeroPos) * servoRadPerPos}，
 *       其中 {@code estimatedPos} 由 {@link YawTravelEstimator} 按行程时间推进得到；</li>
 *   <li>到位误差：{@code error = normalizeAngle(targetYaw - estimatedYaw)}。</li>
 * </ul>
 *
 * <p><b>无反馈说明</b>：舵机没有位置反馈，本控制器<b>无法测量</b>真实位置，
 * "到位"只是"按行程时间推算应该已经转到位"，失去物理校验能力（舵机卡死或被推偏无法察觉）。
 * 因此默认取保守系数 {@link #travelTimeScale} &lt; 1，使到位判据<b>偏晚</b>（偏安全）。
 *
 * <p><b>位置保持</b>：舵机每帧接收位置指令并在内部保持；{@link #stop()} 只清状态、
 * 不再写位置（舵机保持最后指令）。
 *
 * <p>用法：每帧调用一次 {@link #update(double)}，返回行程时间估计判定的到位状态。
 */
@Config
public class YawController {

    // ==================== 设备名 ====================

    public static final String SERVO_BIG = "yawBig";
    public static final String SERVO_SMALL = "yawSmall";

    // ==================== 超参数 (FTC Dashboard 实时生效) ====================

    /**
     * 平转机构最大角度绝对值（弧度），目标会被钳制到 ±该值。
     * 舵机行程 0→1 对应炮台 +67.5°→−67.5°，故机械行程为 ±3π/8（±67.5°）。
     */
    public static double yawRange = Math.PI * 3 / 8;

    /**
     * yaw = 0 时的舵机位置（行程中点：舵机 0.5 ↔ 炮台 0°）。
     * 固定常量：复位/校准流程不允许修改；需要调整时直接改此处的值。
     */
    private static final double bigServoZeroPos = 0.5;
    private static final double smallServoZeroPos = 0.5;

    /**
     * 每 1.0 舵机位置对应的炮台转角（rad，符号含方向）。
     * 舵机位置 +1（0→1）时炮台由 +67.5° 转到 −67.5°，即转角随位置**减小**，
     * 故系数取负：−(135°) = −3π/4。
     */
    public static double bigServoRadPerPos = -Math.PI * 3 / 4;
    public static double smallServoRadPerPos = -Math.PI * 3 / 4;

    /** 舵机允许位置区间（机械限位保护） */
    public static double bigServoMinPos = 0.0;
    public static double bigServoMaxPos = 1.0;
    public static double smallServoMinPos = 0.0;
    public static double smallServoMaxPos = 1.0;

    /**
     * 大炮台舵机**转全行程（0→1）所需时间**（秒），实机标定后填入。
     * 由 {@code TurretPanCalibration} 的行程时间测量模式测得（取多轮最小值）。
     */
    public static double bigFullTravelTime = 1.0;

    /** 小炮台舵机转全行程（0→1）所需时间（秒），实机标定后填入 */
    public static double smallFullTravelTime = 1.0;

    /**
     * 保守系数（0..1]）：估计速度 = {@code scale / fullTravelTime}。
     * 小于 1 表示估计慢于真实行程，到位判据偏晚（偏安全）；默认 0.85。
     */
    public static double travelTimeScale = 0.85;

    /** 目标死区（弧度）：小于该变化不下发新舵机位置，防舵机高频抖动 */
    public static double targetDeadbandRad = 0.005;

    /** 到位判据：|目标 − 估计位置换算的角度| ≤ 该值 */
    public static double onTargetToleranceRad = 0.03;

    /** 连续满足容差的帧数（消抖）后才判到位 */
    public static int onTargetFrames = 3;

    // ==================== 运行时状态 ====================

    public final Turret.Side side;
    public final Servo servo;

    private final Telemetry telemetry;

    /** 行程时间开环位置估计器 */
    private final YawTravelEstimator travelEstimator = new YawTravelEstimator();

    /** 最近一次下发的（已钳制、死区保持后的）目标角度 */
    private double targetYaw = 0;
    /** 已 latch 的目标角度（死区保持用），NaN = 尚未建立 */
    private double heldTargetYaw = Double.NaN;
    /** 最近一次下发的舵机位置 */
    private double servoPos = 0;
    /** 最近一次估计的实际舵机位置（0..1） */
    private double estimatedPos = 0;
    /** 最近一次由估计位置换算出的实际 yaw（rad） */
    private double estimatedYaw = 0;
    /** 最近一次到位误差（rad） */
    private double error = 0;
    /** 最近一次到位标志 */
    private boolean onTarget = false;
    /** 连续满足容差的帧数 */
    private int onTargetCount = 0;
    /** 上一帧时间戳（秒） */
    private double lastUpdateTime = 0;
    /** 是否已完成"启动同步"（见 update() 中的最坏情况基准） */
    private boolean synced = false;

    public YawController(HardwareMap hardwareMap, Telemetry telemetry, Turret.Side side) {
        this.telemetry = telemetry;
        this.side = side;
        boolean big = (side == Turret.Side.BIG);
        this.servo = hardwareMap.get(Servo.class, big ? SERVO_BIG : SERVO_SMALL);
        stop();
    }

    /**
     * 每帧调用一次：钳制目标 → 换算并写舵机位置 → 推进位置估计 → 到位判定。
     *
     * @param yaw 目标平转角（弧度，0 表示朝车头）
     * @return 行程时间估计判定是否到位（连续 {@link #onTargetFrames} 帧误差在容差内）
     */
    public boolean update(double yaw) {
        if (!Double.isFinite(yaw)) {
            stop();
            return false;
        }

        double clamped = Math.max(-yawRange, Math.min(yawRange, yaw));
        if (Double.isNaN(heldTargetYaw)
                || Math.abs(clamped - heldTargetYaw) >= targetDeadbandRad) {
            heldTargetYaw = clamped;
        }
        targetYaw = heldTargetYaw;

        double radPerPos = (side == Turret.Side.BIG) ? bigServoRadPerPos : smallServoRadPerPos;
        if (Math.abs(radPerPos) < 1e-9) {
            radPerPos = 1.0;
        }
        double minPos = (side == Turret.Side.BIG) ? bigServoMinPos : smallServoMinPos;
        double maxPos = (side == Turret.Side.BIG) ? bigServoMaxPos : smallServoMaxPos;
        double zeroPos = (side == Turret.Side.BIG) ? bigServoZeroPos : smallServoZeroPos;
        double rawPos = zeroPos + targetYaw / radPerPos;
        double lo = Math.max(0.0, Math.min(minPos, maxPos));
        double hi = Math.min(1.0, Math.max(minPos, maxPos));
        servoPos = Math.max(lo, Math.min(hi, rawPos));
        servo.setPosition(servoPos);

        // ---- 行程时间开环推进估计位置（替代电位器反馈）----
        if (!synced) {
            // 启动同步：舵机上电时的真实位置未知，若直接假定"已在目标位置"，
            // 会在炮台还在转动时就判到位并开火。故按**最坏情况**建立基准：
            // 假定舵机停在离目标最远的一端，估计器因此必须走完一整段行程才可能到位。
            // 真实行程 ≤ 满行程，故该基准只会让到位判得**偏晚**（偏安全）。
            double worstCaseStart = (servoPos <= 0.5) ? 1.0 : 0.0;
            travelEstimator.reset(worstCaseStart);
            synced = true;
        }
        double now = seconds();
        double dt = (lastUpdateTime == 0) ? 0.02 : (now - lastUpdateTime);
        lastUpdateTime = now;
        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }
        double fullTravel = (side == Turret.Side.BIG) ? bigFullTravelTime : smallFullTravelTime;
        estimatedPos = travelEstimator.update(servoPos, dt, fullTravel, travelTimeScale);
        estimatedYaw = (estimatedPos - zeroPos) * radPerPos;

        error = Vector2D.normalizeAngle(targetYaw - estimatedYaw);

        if (Math.abs(error) <= onTargetToleranceRad) {
            if (onTargetCount < onTargetFrames) {
                onTargetCount++;
            }
        } else {
            onTargetCount = 0;
        }
        onTarget = onTargetCount >= onTargetFrames;
        return onTarget;
    }

    // ==================== 读取 ====================

    /** @return 大炮台 yaw = 0 对应的舵机位置（固定常量，运行时不可修改） */
    public static double getBigServoZeroPos() {
        return bigServoZeroPos;
    }

    /** @return 小炮台 yaw = 0 对应的舵机位置（固定常量，运行时不可修改） */
    public static double getSmallServoZeroPos() {
        return smallServoZeroPos;
    }

    /**
     * @return 最近一次估计的实际 yaw（rad，(-π, π]）。
     *         <b>注意：这是按行程时间推算的估计值，不是测量值</b>（舵机无位置反馈）。
     */
    public double getCurrentYaw() {
        return estimatedYaw;
    }

    /**
     * @return 最近一次估计的实际 yaw（rad，(-π, π]），别名，语义更明确。
     *         <b>注意：这是按行程时间推算的估计值，不是测量值</b>。
     */
    public double getEstimatedYaw() {
        return estimatedYaw;
    }

    /**
     * @return 最近一次估计的实际舵机位置（0..1），用于"就地零位"标定。
     *         <b>注意：这是估计值，不是测量值</b>。
     */
    public double getEstimatedServoPos() {
        return estimatedPos;
    }

    /** @return 最近一次下发的目标平转角（弧度，钳制后） */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return onTarget;
    }

    /** @return 最近一次到位误差（弧度，对估计位置） */
    public double getError() {
        return error;
    }

    /** @return 最近一次下发的舵机位置（指令值） */
    public double getServoPos() {
        return servoPos;
    }

    /** @return 本控制器对应的炮台侧别 */
    public Turret.Side getSide() {
        return side;
    }

    /**
     * 停止平转：只清到位状态与误差，不再向舵机写位置（舵机保持最后指令）。
     * 同时作废启动同步——下次 {@link #update(double)} 会重新按最坏情况建立基准。
     */
    public void stop() {
        onTarget = false;
        onTargetCount = 0;
        error = 0;
        heldTargetYaw = Double.NaN;
        lastUpdateTime = 0;
        synced = false;
        double zeroPos = (side == Turret.Side.BIG) ? bigServoZeroPos : smallServoZeroPos;
        travelEstimator.reset(zeroPos);
        estimatedPos = zeroPos;
        estimatedYaw = 0;
    }

    /** 输出遥测（只读 update() 缓存，调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        String p = (side == Turret.Side.BIG) ? "Big " : "Small ";
        telemetry.addData(p + "Yaw target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData(p + "Yaw est (deg)", "%.1f", Math.toDegrees(estimatedYaw));
        telemetry.addData(p + "Yaw error (deg)", "%.1f", Math.toDegrees(error));
        telemetry.addData(p + "Yaw on target", onTarget);
        telemetry.addData(p + "Yaw servo pos", "%.3f", servoPos);
        telemetry.addData(p + "Yaw est pos", "%.3f", estimatedPos);
        telemetry.addData(p + "Yaw travel (s)", "%.2f",
                (side == Turret.Side.BIG) ? bigFullTravelTime : smallFullTravelTime);
    }
}
