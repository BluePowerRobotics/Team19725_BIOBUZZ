package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 平转机构中间层：把<strong>绝对角 y</strong> 与底层<strong>相对角 x</strong> 关联起来。
 *
 * <p><b>层级</b>（严格单级调用）：
 * <pre>
 * OpMode → Turret → YawController → YawControl → 平转电机
 *                ←         ←          ← 实际 x
 * </pre>
 * <ul>
 *   <li>向上：从 {@link RobotPosition} 读取磁传感器上传的布尔值；磁铁触发时用
 *       {@link RobotPosition#getTurretAbsoluteYaw()} 得到绝对角 y 的预设值；</li>
 *   <li>内部：{@code x0 = y - x}，其中 x 是 {@link YawControl} 上传的实际相对角；</li>
 *   <li>向下：{@link #update(double)} 收到绝对角目标 y，换算成相对角目标
 *       {@code x = y - x0} 后下发给 {@link YawControl}；</li>
 *   <li>对外：{@link #getCurrentYaw()} 返回绝对角 {@code y = x + x0}。</li>
 * </ul>
 *
 * <p><b>标定</b>：每次磁传感器触发都会刷新 x0。未标定前 x0 = 0（绝对角 = 相对角），
 * 上电后第一次经过磁铁标记位置即完成绝对角对齐，并持续用它修正编码器漂移。
 *
 * <p><b>目标钳制</b>：绝对角目标被钳制到 ±{@link #yawRange}，避免撞机械限位。
 */
@Config
public class YawController {

    // ==================== 超参数 (FTC Dashboard 实时生效) ====================

    /** 绝对平转角绝对值上限（弧度），绝对角目标会被钳制到 ±该值 */
    public static double yawRange = Math.PI / 2;

    // ==================== 部件 ====================

    /** 下层：相对角 x 的电机闭环（编码器、PIDF、功率都在这一层） */
    public final YawControl yawControl;

    private final Telemetry telemetry;

    // ==================== 运行时状态 ====================

    /** 绝对角 y 与相对角 x 的偏移，满足 y = x + yawOffset（即 x0 = y - x） */
    private double yawOffset = 0;
    /** 是否已用磁传感器完成过绝对角标定 */
    private boolean calibrated = false;

    /** 最近一次下发的绝对角目标 y（钳制后，弧度） */
    private double targetYaw = 0;
    /** 最近一次计算的绝对角实际值 y = x + x0（弧度） */
    private double currentYaw = 0;

    public YawController(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.yawControl = new YawControl(hardwareMap, telemetry);
    }

    /**
     * 每帧调用一次：读取磁传感器结果 → 换算相对角目标 → 下发底层闭环。
     *
     * @param yaw 炮台绝对角目标 y（弧度，0 表示朝车头），超出 ±{@link #yawRange} 会被钳制
     * @return 平转机构是否已到达目标绝对角
     */
    public boolean update(double yaw) {
        // ---- 1. 向上读取：磁传感器触发时，用预设绝对角重新标定 x0 = y - x ----
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition != null && robotPosition.isTurretMagnetTriggered()) {
            yawOffset = robotPosition.getTurretAbsoluteYaw() - yawControl.getCurrentYaw();
            calibrated = true;
        }

        // ---- 2. 向下传输：绝对角目标 y → 相对角目标 x = y - x0 ----
        targetYaw = Math.max(-yawRange, Math.min(yawRange, yaw));
        double targetRelativeYaw = targetYaw - yawOffset;
        boolean onTarget = yawControl.update(targetRelativeYaw);

        // ---- 3. 上传：相对角实际值 x → 绝对角实际值 y = x + x0 ----
        currentYaw = yawControl.getCurrentYaw() + yawOffset;
        return onTarget;
    }

    /** 停止平转（功率归零并复位控制器状态），不改变机械位置 */
    public void stop() {
        yawControl.stop();
    }

    // ==================== 读取 ====================

    /** @return 最近一次 update() 计算出的绝对角 y（弧度） */
    public double getCurrentYaw() {
        return currentYaw;
    }

    /** @return 最近一次 update() 采到的相对角 x（弧度，来自 YawControl 的上传值） */
    public double getCurrentRelativeYaw() {
        return yawControl.getCurrentYaw();
    }

    /** @return 绝对角与相对角的偏移 x0 = y - x（弧度） */
    public double getYawOffset() {
        return yawOffset;
    }

    /** @return 是否已由磁传感器完成过绝对角标定 */
    public boolean isCalibrated() {
        return calibrated;
    }

    /** @return 最近一次下发的绝对角目标 y（弧度，钳制后） */
    public double getTargetYaw() {
        return targetYaw;
    }

    /** @return 最近一次计算的到位标志 */
    public boolean isOnTarget() {
        return yawControl.isOnTarget();
    }

    /** @return 最近一次下发的功率 */
    public double getPower() {
        return yawControl.getPower();
    }

    /** 输出遥测（只读 update() 缓存，调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        telemetry.addData("Yaw y target (deg)", "%.1f", Math.toDegrees(targetYaw));
        telemetry.addData("Yaw y current (deg)", "%.1f", Math.toDegrees(currentYaw));
        telemetry.addData("Yaw x0 offset (deg)", "%.1f", Math.toDegrees(yawOffset));
        telemetry.addData("Yaw calibrated", calibrated);
        yawControl.setTelemetry();
    }
}
