package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 平转<b>解算层</b>：把"希望指向角"钳制到机械范围、抑制 ±2π 折返，再交给执行层
 * {@link YawControl} 做闭环；每帧一次 {@link #update(double)}，向上返回到位结果。
 *
 * <p><b>职责边界</b>
 * <ul>
 *   <li>本类：目标解算（±{@link #yawRange} 钳制、{@link #yawSeamHysteresis} 折返抑制），
 *       不接触电机与编码器；</li>
 *   <li>{@link YawControl}：tick 换算 + PIDSVA 闭环 + 驱动 {@code yawMotor}
 *       （参数在 FTC Dashboard 的 {@code YawControl} 分组）。</li>
 * </ul>
 *
 * <p><b>坐标换算</b>：场地航向 y 与电机侧相对角 x 满足 {@code y = x + x0}
 * （x0 为零位偏置），本类只处理 x 一侧的角度目标，tick 换算由执行层完成。
 *
 * <p><b>目标来源</b>：自动瞄准时由 {@code Turret} 依据 {@code RobotPosition} 位姿解算；
 * 手动模式下由操作手直接给出。两条来源都在"需要时"发生，而本类的 update 每帧必须被调用一次。
 */
@Config
public class YawController {

    /** 平转机构最大角度绝对值（弧度），目标会被钳制到 ±该值 */
    public static double yawRange = Math.PI;

    /**
     * 折返抑制窗口（弧度）：目标在 ±yawRange 两端出现同一朝向的两种表示
     * （如 +π−ε ↔ −π+ε）时，若折算成最短角差不超过该值，就保持上一帧目标，不整圈反转。
     *
     * <p><b>必须与 {@code YawControl.onTargetTolerance} 独立</b>：到位容差 0.02 rad 只有 ±0.57°，
     * 定位/解算噪声（正后方附近通常 1°~3°）很容易越过该窗口，此时判据不成立，
     * 炮台会按 ≈350° 整圈行程扫过去，扫回时再反向扫一次。
     *
     * <p>取 0.1 rad（≈5.7°）可覆盖常规定位噪声。抑制期间的实际偏差会记入
     * {@link #getSeamError()} 并作为附加残差传入执行层，参与到位判据。
     */
    public static double yawSeamHysteresis = 0.1;

    /** 执行层：tick 换算 + 位置闭环 + 电机（本类在构造时创建并持有） */
    private final YawControl yawControl;
    private final Telemetry telemetry;

    /** 最近一次下发的目标平转角（钳制后，弧度） */
    private double targetYaw = 0;
    /** 最近一次 update() 的折返抑制残差 (rad)：保持旧目标时与真实期望方向的物理偏差 */
    private double cachedSeamError = 0;

    public YawController(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.yawControl = new YawControl(hardwareMap, telemetry);
    }

    /**
     * 每帧调用一次：解算目标并推进执行层。
     *
     * <p>目标在 ±{@code yawRange} 两端出现同一朝向的两种 2π 表示（例如 +π−ε ↔ −π+ε）
     * 且最短角差不超过 {@link #yawSeamHysteresis} 时，会保持上一帧目标，避免在正后方附近
     * 逐帧整圈反转。
     *
     * @param yaw 目标平转角（弧度，0 表示朝车头），超出 ±{@link #yawRange} 会被钳制
     * @return 平转机构是否已到位（详见 {@link YawControl#update(double, double)}）
     */
    public boolean update(double yaw) {
        // 非有限目标（如定位/解算异常）直接停转，避免 NaN 传入执行层
        if (!Double.isFinite(yaw)) {
            stop();
            return false;
        }
        double target = applySeamSuppression(yaw);
        return yawControl.update(target, cachedSeamError);
    }

    /**
     * 钳制目标并做折返（±2π）抑制，结果写入 {@link #targetYaw} 与 {@link #cachedSeamError}。
     *
     * <p>±yawRange 两端在物理上可能是"同一朝向的两种表示"。例如目标从 +π−ε 抖到 −π+ε 时，
     * 两个表示相差 2π，直接下发会让炮台按整圈行程反转（满功率扫过全程、并在两端之间反复
     * 来回，永远到不了位）。判据：与原目标的角度差超过 π（说明落在另一侧端点），但折算成
     * 最短角差后不超过折返抑制窗口 → 视为同一朝向，保持上一帧目标。
     *
     * <p>注意这里不能用到位容差：它只有 0.02 rad，正后方附近 1° 以上的定位噪声就足以让
     * 判据失效并触发整圈扫动。抑制时记录"保持目标"与真实期望方向的物理角差
     * （≤ yawSeamHysteresis），作为附加残差传入执行层参与到位判据，避免炮台带着偏角被判到位。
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
        cachedSeamError = 0;
        yawControl.stop();
    }

    // ==================== 读取（解算层 + 执行层透传） ====================

    /** @return 最近一次下发的目标平转角（弧度，钳制后） */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次 update() 的折返抑制残差（弧度），未抑制时为 0 */
    public double getSeamError() {
        return cachedSeamError;
    }

    /** @return 最近一次 update() 采到的平转角（弧度，已扣除零位），透传执行层 */
    public double getCurrentYaw() {
        return yawControl.getCurrentYaw();
    }

    /** @return 实测平转角（直接读编码器，用于手动模式首帧初始化），透传执行层 */
    public double getMeasuredYaw() {
        return yawControl.getMeasuredYaw();
    }

    /** @return 最近一次 update() 采到的编码器读数 (tick)，透传执行层 */
    public double getTicks() {
        return yawControl.getTicks();
    }

    /** @return 最近一次计算的到位标志，透传执行层 */
    public boolean isOnTarget() {
        return yawControl.isOnTarget();
    }

    /** @return 最近一次下发的功率，透传执行层 */
    public double getPower() {
        return yawControl.getPower();
    }

    /** 输出遥测：解算层输出目标/误差/折返残差，其余由执行层输出（避免同名键重复） */
    public void setTelemetry() {
        telemetry.addData("Yaw target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData("Yaw error (deg)", "%.1f", Math.toDegrees(targetYaw - getCurrentYaw()));
        telemetry.addData("Yaw seam error (deg)", "%.1f", Math.toDegrees(cachedSeamError));
        yawControl.setTelemetry();
    }
}
