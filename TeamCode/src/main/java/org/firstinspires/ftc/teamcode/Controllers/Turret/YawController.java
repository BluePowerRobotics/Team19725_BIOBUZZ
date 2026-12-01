package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 平转解算层：把「期望指向角」处理成可下发的目标角，再交给执行层 {@link YawControl}。
 *
 * <p><b>分层</b>（与架构图一致，每帧一次向下、一次向上）：
 * <pre>
 * Turret → YawController（本类：钳制 ±yawRange、±2π 折返抑制）
 *              ↓ 目标角 + 折返残差
 *         YawControl（tick 换算 + PIDSVA 位置闭环 + 驱动平转电机）
 * </pre>
 * 本类<b>不接触电机与编码器</b>，闭环参数与零位标定全部在 {@link YawControl} 中。
 *
 * <p><b>角度约定</b>：yaw = 0 表示两个发射器朝向车头方向，逆时针为正
 * （与 {@code FTC_Format.md} 的相对坐标系一致）。
 *
 * <p>用法：每帧调用一次 {@link #update(double)}，返回平转机构是否已到位。
 */
@Config
public class YawController {

    // ==================== 超参数 (FTC Dashboard 实时生效) ====================

    /** 平转机构最大角度绝对值（弧度），目标会被钳制到 ±该值 */
    public static double yawRange = Math.PI;

    /**
     * 折返抑制窗口（弧度）：目标在 ±yawRange 两端出现同一朝向的两种表示
     * （如 +π−ε ↔ −π+ε）时，若折算成最短角差不超过该值，就保持上一帧目标，不整圈反转。
     *
     * <p><b>必须与 {@code YawControl.onTargetTolerance} 独立</b>。到位容差 0.02 rad 只有
     * ±0.57°，定位/解算噪声（正后方附近通常有 1°~3°）很容易越过该窗口：此时两种表示折算后
     * 相差 2ε 超过容差，判据不成立，炮台会按 2π−2ε（≈350°）整圈行程扫过去，扫回时再反向扫一次。
     *
     * <p>取 0.1 rad（≈5.7°）可覆盖常规定位噪声，抑制后的最大物理指向误差为 2ε ≤ 0.1 rad。
     * 代价是正后方附近的目标变更若超过该窗口仍会绕行整圈——硬限位下那是唯一可达路径。
     * <p>抑制期间的实际偏差会记入 {@link #getSeamError()} 并参与到位判据，因此"判到位"不会
     * 再出现"炮台实际偏着"的情况。
     */
    public static double yawSeamHysteresis = 0.1;

    // ==================== 运行时状态 ====================

    /** 执行层：负责 tick 换算、PIDSVA 闭环与电机输出 */
    private final YawControl yawControl;
    private final Telemetry telemetry;

    /** 最近一次下发的目标平转角（钳制、抑制后，弧度） */
    private double targetYaw = 0;
    /** 最近一次 update() 的折返抑制残差 (rad)：保持旧目标时与真实期望方向的物理偏差 */
    private double cachedSeamError = 0;

    public YawController(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.yawControl = new YawControl(hardwareMap, telemetry);
    }

    /**
     * 每帧调用一次：钳制目标角度、做折返抑制，然后交给执行层闭环。
     *
     * @param yaw 目标平转角（弧度，0 表示朝车头），超出 ±{@link #yawRange} 会被钳制
     * @return 平转机构是否已到达目标角度（判据见 {@link YawControl#update(double, double)}）
     */
    public boolean update(double yaw) {
        // 非有限目标（如定位/解算异常）直接停转，避免 NaN 传入执行层
        if (!Double.isFinite(yaw)) {
            stop();
            return false;
        }
        targetYaw = applySeamSuppression(yaw);
        // 折返残差作为"附加指向误差"交给执行层参与到位判据
        return yawControl.update(targetYaw, cachedSeamError);
    }

    /**
     * 钳制目标并做折返（±2π）抑制，结果写入 {@link #targetYaw} 与 {@link #cachedSeamError}。
     *
     * <p>±yawRange 两端在物理上可能是"同一朝向的两种表示"。例如目标从 +π−ε 抖到 −π+ε 时，
     * 两个表示相差 2π，直接下发会让炮台按整圈行程反转（满功率扫过全程、并在两端之间反复
     * 来回，永远到不了位）。判据：与原目标的角度差超过 π（说明落在另一侧端点），但折算成
     * 最短角差后不超过折返抑制窗口 yawSeamHysteresis（说明物理朝向几乎没变）→ 视为同一朝向，
     * 保持上一帧目标。
     *
     * <p>注意这里不能用到位容差：它只有 0.02 rad，正后方附近 1° 以上的定位噪声就足以让判据
     * 失效并触发整圈扫动。只抑制小角差抖动；真实的超窗口目标变更照常下发（此时绕行是其唯一
     * 可达路径）。抑制时记录"保持目标"与真实期望方向的物理角差（≤ yawSeamHysteresis），
     * 供到位判据使用：否则炮台会带着最多 0.1 rad 的偏角被判到位并自动扣扳机。
     *
     * @return 本帧实际使用的（已钳制、已抑制）目标平转角
     */
    private double applySeamSuppression(double yaw) {
        double requestedYaw = Math.max(-yawRange, Math.min(yawRange, yaw));

        double seamError = 0.0;
        double deltaYaw = requestedYaw - targetYaw;
        if (Math.abs(deltaYaw) > Math.PI
                && Math.abs(Vector2D.normalizeAngle(deltaYaw)) <= yawSeamHysteresis) {
            seamError = Math.abs(Vector2D.normalizeAngle(deltaYaw));
            requestedYaw = targetYaw;
        }
        cachedSeamError = seamError;
        targetYaw = requestedYaw;
        return targetYaw;
    }

    /** 停止平转（功率归零并复位执行层状态），不改变机械位置 */
    public void stop() {
        yawControl.stop();
        cachedSeamError = 0;
    }

    // ==================== 读取（透传执行层） ====================

    /** @return 最近一次采到的平转角（弧度，已扣除零位） */
    public double getCurrentYaw() {
        return yawControl.getCurrentYaw();
    }

    /**
     * 实时读取平转角（弧度，已扣除零位）：直接读编码器，不依赖本帧 {@code update()}。
     * 用于手动模式首帧初始化（此时缓存值尚未建立）。
     */
    public double getMeasuredYaw() {
        return yawControl.getMeasuredYaw();
    }

    /** @return 最近一次下发的目标平转角（弧度，钳制后） */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return yawControl.isOnTarget();
    }

    /** @return 最近一次采到的编码器读数 (tick) */
    public double getTicks() {
        return yawControl.getTicks();
    }

    /** @return 最近一次 update() 的折返抑制残差（弧度）：保持旧目标时与真实期望方向的物理偏差 */
    public double getSeamError() {
        return cachedSeamError;
    }

    /** @return 最近一次下发的功率 */
    public double getPower() {
        return yawControl.getPower();
    }

    /** 输出遥测（只读 update() 缓存，调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        telemetry.addData("Yaw target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData("Yaw error (deg)", "%.1f", Math.toDegrees(targetYaw - getCurrentYaw()));
        telemetry.addData("Yaw seam error (deg)", "%.1f", Math.toDegrees(cachedSeamError));
        // current / rate / power / onTarget / ticks 由执行层输出，避免同名键重复
        yawControl.setTelemetry();
    }
}
