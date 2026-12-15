package org.firstinspires.ftc.teamcode.Controllers.Turret;

import static org.firstinspires.ftc.teamcode.utility.Time.seconds;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 单侧炮台控制器：1 个 {@link Shooter} + 1 个平转执行器（{@link YawController}：舵机 + 绝对编码器）。
 *
 * <p><b>每台机器人持有两个实例</b>：{@code turretBig = new Turret(hardwareMap, telemetry, Side.BIG)}、
 * {@code turretSmall = new Turret(hardwareMap, telemetry, Side.SMALL)}。两侧各自独立瞄准、
 * 独立预载、独立判到位与扣扳机，互不依赖对方几何。
 *
 * <p><b>自动瞄准</b>：每个炮台指向"<b>本炮台位置 → 球门两端点</b>"两条方向的角平分线
 * （{@link AimGeometry#bisectorToGoalYaw}）。"哪一侧允许发射"由上层（{@code TeleOpMainBase} /
 * 自动 Action）通过 {@code allowFire} 决定。
 *
 * <p><b>手动平转</b>：{@link #updateManual} 按摇杆角速度积分，支持 REL（相对车体）/
 * ABS（锁场地朝向）/ GOAL（锁相对球门方位）三种模式，GOAL 的基准方位同样取本炮台的平分线。
 */
@Config
public class Turret {

    // ==================== 超参数 ====================

    /**
     * 大球发射器旋转中心在地面的投影，在相对坐标系中的坐标（英寸）。
     * 相对坐标系（RoadRunner）：x 指向车头，y 指向车体左侧。
     */
    public static Vector2D RelPosBig = new Vector2D(-2.362, -4.173);

    /** 小球发射器旋转中心在地面的投影（相对坐标系，英寸） */
    public static Vector2D RelPosSmall = new Vector2D(-2.362, 4.567);

    /** 场地中心（用于平分线 180° 退化时选择指向半侧），与 {@link HypParams} 场地原点一致 */
    private static final Vector2D FIELD_CENTER = new Vector2D(0, 0);

    /**
     * 自动发射时扳机的最短连续释放时间 (秒)。
     *
     * <p>飞轮到位判据见 {@link Shooter#isReady()}，其底层稳态计数在任何目标转速变化时清零；
     * 自动瞄准下转速随射程逐帧重算，到位状态会在边界附近逐帧抖动。若每帧重新决定扳机，
     * 扳机会随之逐帧开合，装填被打断。取不小于舵机单次动作时间（约 0.15 s）即可
     * 把抖动吸收成一次连续释放；条件连续失效超过该时长后才关闭。
     *
     * <p><b>保持窗口只吸收"转速/俯仰就绪"的抖动，不吸收指向失效</b>：窗口内仍要求
     * {@code autoYawFeasible} 与平转到位。
     *
     * <p>取消允许发射、平转超限、指向失效与强制释放松手都立即关闭，不进入保持窗口。
     */
    public static double fireHoldTime = 0.15;

    /** 自动阶段由上层 Action 临时指定的扳机保持时长（秒）；{@code <= 0} 表示使用全局值 */
    private double fireHoldTimeOverride = -1;

    // ==================== 器件名（按侧分派） ====================

    private static final String BIG_MOTOR = "shooterBig";
    private static final String BIG_PITCH_SERVO = "pitchBig";
    private static final String BIG_TRIGGER_SERVO = "triggerBig";

    private static final String SMALL_MOTOR = "shooterSmall";
    private static final String SMALL_PITCH_SERVO = "pitchSmall";
    private static final String SMALL_TRIGGER_SERVO = "triggerSmall";

    /** 炮台侧别：决定电机/舵机设备名、机构参数、相对位置与遥测前缀 */
    public enum Side { BIG, SMALL }

    // ==================== 部件 ====================

    /** 平转执行器（舵机 + 绝对编码器） */
    public final YawController yawController;
    /** 本侧发射器 */
    public final Shooter shooter;

    private final Side side;
    private final String name;
    private final Vector2D relPos;
    private final Telemetry telemetry;

    // ==================== 自动瞄准运行时状态（供遥测） ====================

    /** 炮台当前由哪条路径驱动（决定遥测分段，且互斥） */
    private AimSource aimSource = AimSource.NONE;

    private enum AimSource { NONE, AUTO, MANUAL }

    /** 最近一次解算的平转目标（车体相对，弧度，未钳制） */
    private double autoYawTarget = 0;
    /** 最近一次解算的平转目标是否在 ±{@link YawController#getYawRange()} 内 */
    private boolean autoYawFeasible = false;
    /** 最近一次预载是否开启 */
    private boolean autoPreloadEnabled = true;
    /** 最近一次车辆中心是否位于不可发射区 */
    private boolean autoInNoShootArea = false;
    /** 最近一次解算结果；{@link RobotPosition} 不可用时为 null */
    private Shooter.ShotSolution autoSolution;
    /** 自动扳机状态机 */
    private final TriggerGate gate = new TriggerGate();
    /** 底盘已对准（平转目标强制为 0） */
    private boolean chassisAimMode = false;

    // ==================== 手动平转状态 ====================

    /**
     * 手动平转模式：决定摇杆速率积分所维持的量。
     */
    public enum YawMode {
        /** 维持相对朝向：锁定车体坐标系下的平转角（饱和在本侧 ±yawRange） */
        RELATIVE,
        /** 维持绝对朝向：锁定场地坐标系方向，车体旋转时平转自动反向补偿 */
        ABSOLUTE,
        /** 维持与球门夹角：锁定相对球门方位的偏差；偏差为 0 时与自动瞄准同向 */
        GOAL
    }

    private YawMode manualYawMode = YawMode.RELATIVE;
    /** 当前模式被维持的角度（弧度）：REL=车体相对 yaw；ABS=场地绝对朝向；GOAL=相对球门方位偏差 */
    private double manualAngle = 0;
    /** 手动模式是否已用实测角初始化状态 */
    private boolean manualInitialized = false;
    /** 上一次 updateManual 的调用时刻 (秒)，用于积分 dt */
    private double lastManualTime = 0;
    /** 最近一次 updateManual 算出的车体相对目标（已钳制，供遥测） */
    private double manualYawTarget = 0;
    /** 最近一次可解的球门方位（车体相对，弧度）：GOAL 模式退化时保持此值；NaN = 尚无有效值 */
    private double lastGoalBodyYaw = Double.NaN;
    /** 手动模式上一帧的扳机释放状态，用于检测"发射完成"下降沿 → 清空球道计数 */
    private boolean lastTrigger = false;

    /**
     * @param hardwareMap 硬件映射
     * @param telemetry   遥测
     * @param side        本实例负责的炮台侧别
     */
    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Side side) {
        this.telemetry = telemetry;
        this.side = (side != null) ? side : Side.BIG;
        boolean big = this.side == Side.BIG;
        this.name = big ? "Big" : "Small";
        this.relPos = big ? RelPosBig : RelPosSmall;
        this.yawController = new YawController(hardwareMap, telemetry, this.side);
        this.shooter = new Shooter(hardwareMap, telemetry,
                big ? BIG_MOTOR : SMALL_MOTOR,
                big ? BIG_PITCH_SERVO : SMALL_PITCH_SERVO,
                big ? BIG_TRIGGER_SERVO : SMALL_TRIGGER_SERVO,
                big ? Shooter.BIG_PARAMS : Shooter.SMALL_PARAMS);
        stop();
    }

    /** @return 本实例负责的炮台侧别 */
    public Side getSide() {
        return side;
    }

    /** @return 侧别名（"Big" / "Small"），用于遥测前缀 */
    public String getName() {
        return name;
    }

    /** @return 本侧发射器 */
    public Shooter getShooter() {
        return shooter;
    }

    // ==================== 直接目标（手动直驱 / 停靠） ====================

    /**
     * 每帧调用一次：直接下发平转、俯仰、转速与扳机。
     *
     * @param yaw     目标平转角（弧度，0 = 车头，超出本侧 ±yawRange 会被钳制）
     * @param pitch   俯仰舵机目标位置
     * @param speed   飞轮目标转速 (tick/s)
     * @param trigger 扳机是否释放（true = 释放/发射）
     * @return 平转到位且机构就绪
     */
    public boolean update(double yaw, double pitch, int speed, boolean trigger) {
        aimSource = AimSource.NONE;
        gate.clear();
        lastTrigger = false;
        manualInitialized = false;

        boolean yawReady = yawController.update(yaw);
        boolean mechReady = shooter.update(speed, pitch, trigger);
        return yawReady && mechReady;
    }

    /**
     * 收纳（复位）姿态：平转朝车头 0 rad、俯仰压到本侧机械行程末端、飞轮停转、扳机关闭。
     *
     * <p><b>必须每帧调用</b>：舵机靠位置指令保持，停止更新后会停在最后指令处。
     */
    public boolean updateStow() {
        return update(0.0, shooter.getParams().pitchMax, 0, false);
    }

    // ==================== 自动瞄准 ====================

    /**
     * 自动瞄准：每帧调用一次。位姿与球门从 {@link RobotPosition} 读取。
     *
     * <p>平转目标 = 本炮台到球门两端点的角平分线（{@link AimGeometry#bisectorToGoalYaw}）；
     * 射程沿该方向到球门面 {@code x = goal.x}，由 {@link Shooter#solveAtRange} 解算转速与仰角。
     *
     * <p><b>目标分配</b>（本侧独立）：
     * <ul>
     *   <li>{@code forceRelease} → 采用解算速度与仰角，并强制释放扳机；</li>
     *   <li>平转超限 / 解算无效 → 保持上一帧速度与仰角，期间不自动释放扳机；</li>
     *   <li>{@code allowFire} 且射程有效 → 采用解算值，机构与平转到位即释放扳机，
     *       并至少连续释放 {@link #fireHoldTime} 秒；</li>
     *   <li>否则 → 预载（开关只控制飞轮转速，仰角始终按解算结果）。</li>
     * </ul>
     *
     * @param allowFire   是否允许发射（false 时按预载规则驱动机构）
     * @param preload     是否启用预载（false 时预载转速为 0、远端仰角取最高档）
     * @param forceRelease 是否强制释放扳机（无视就绪与平转超限）
     * @return 本侧当前是否具备发射条件（平转到位 + 机构就绪 + 射程有效）
     */
    public boolean update(boolean allowFire, boolean preload, boolean forceRelease) {
        return updateAuto(allowFire, preload, forceRelease, false);
    }

    /**
     * 自动参数辅助（手动模式按住 Y 时调用）：按自动瞄准解算并下发平转/俯仰/转速，
     * 转速取发射解算值（不按预载上限钳制），扳机恒关。
     *
     * @return 本侧当前是否具备发射条件（仅作遥测参考）
     */
    public boolean updateAutoAssist() {
        return updateAuto(true, true, false, true);
    }

    /**
     * {@link #update(boolean, boolean, boolean)} 与 {@link #updateAutoAssist()} 的共同实现。
     *
     * @param triggerInhibit true = 扳机恒关（但仍按 {@code allowFire} 采用发射解算值）
     */
    private boolean updateAuto(boolean allowFire, boolean preload,
                               boolean forceRelease, boolean triggerInhibit) {
        aimSource = AimSource.AUTO;
        autoPreloadEnabled = preload;
        // 自动模式的扳机完全由 TriggerGate 管理：清掉手动边沿基准，
        // 避免"切自动前手动仍按着"在切回手动时被误判成下降沿
        lastTrigger = false;
        // 自动接管后手动状态作废：下次进入手动时用实测角重新初始化
        manualInitialized = false;

        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d pose = (robotPosition != null) ? robotPosition.getPose2d() : null;
        Pose2d goal = (robotPosition != null) ? robotPosition.getGoalPose() : null;
        if (!isFinitePose(pose) || !isFinitePose(goal)) {
            // 无有效定位/球门：不瞄准也不发射，按"预载关闭"姿态安全停转
            autoSolution = null;
            autoYawFeasible = false;
            autoInNoShootArea = false;
            autoYawTarget = yawController.getTargetYaw();
            gate.clear();

            yawController.update(autoYawTarget);
            shooter.update(0, shooter.getMaxPitch(), false);
            return false;
        }

        Vector2D turretPos = AimGeometry.shooterGroundPos(pose, relPos);
        double heading = pose.heading.toDouble();
        // 底盘已对准球门时平转恒为 0；此时射程必须沿车头方向取，
        // 否则解算出的转速/俯仰与实际出弹射线不一致
        double target = chassisAimMode
                ? 0.0
                : AimGeometry.bisectorToGoalYaw(pose, turretPos, goal,
                        HypParams.GoalHalfWidthIn, FIELD_CENTER);
        double range = Double.isFinite(target)
                ? AimGeometry.rangeAlongRayToX(turretPos, heading + target, goal.position.x)
                : Double.NaN;

        Shooter.ShotSolution sol;
        if (!Double.isFinite(target) || !Double.isFinite(range)) {
            // 平分线退化 / 射线背向球门面：保持上一帧解算（首帧用点解算兜底，
            // 此时 autoYawFeasible=false，不会发射）
            autoYawTarget = yawController.getTargetYaw();
            autoYawFeasible = false;
            sol = (autoSolution != null) ? autoSolution : shooter.solve(pose, goal, relPos);
        } else {
            autoYawTarget = target;
            autoYawFeasible = Math.abs(target) <= yawController.getYawRange();
            sol = shooter.solveAtRange(target, range);
        }
        autoSolution = sol;

        boolean yawReady = yawController.update(autoYawTarget);

        autoInNoShootArea = HypParams.NoShootArea != null
                && HypParams.NoShootArea.Contains(pose.position.x, pose.position.y);

        // 参数辅助时扳机恒关，但 allowFire 仍为 true，以便机构采用发射解算值而非预载钳制值
        boolean triggerOn = !triggerInhibit;
        Target t = resolveTarget(sol, forceRelease, allowFire, preload);
        boolean mechReady = shooter.updateMechanisms(t.speed, t.pitch);

        boolean canFire = autoYawFeasible && yawReady && mechReady && sol.rangeValid;
        boolean yawHoldOk = autoYawFeasible && yawReady;
        double nowSec = seconds();
        double holdSec = fireHoldTimeOverride > 0 ? fireHoldTimeOverride : fireHoldTime;
        gate.update(triggerOn && forceRelease, triggerOn && allowFire,
                autoYawFeasible, canFire, yawHoldOk && sol.rangeValid, nowSec, holdSec);
        shooter.setTrigger(gate.isFired());

        // 发射结束（扳机 true → false 下降沿）→ 清空球道计数
        if (gate.justReleased()) {
            resetBallCount();
        }
        return canFire;
    }

    /** @return 最近一次自动解算是否可用于参数辅助（有定位、平转在限位内、解算存在） */
    public boolean isAutoAimReady() {
        return autoYawFeasible && autoSolution != null;
    }

    /** @return 自动瞄准下本帧扳机是否处于释放状态（含最短保持窗口与强制释放） */
    public boolean isFiring() {
        return gate.isFired();
    }

    /** 临时指定扳机保持时长（秒）：{@code seconds <= 0} 表示恢复全局 {@link #fireHoldTime} */
    public void setFireHoldTimeOverride(double seconds) {
        fireHoldTimeOverride = seconds > 0 ? seconds : -1;
    }

    /** 底盘瞄准模式：开启后平转目标恒为 0（由底盘负责对准），本侧只做俯仰/转速解算 */
    public void setChassisAimMode(boolean enabled) {
        chassisAimMode = enabled;
    }

    /** @return 底盘瞄准模式是否开启 */
    public boolean isChassisAimMode() {
        return chassisAimMode;
    }

    // ==================== 手动平转（速率控制） ====================

    /** @return 当前手动平转模式 */
    public YawMode getManualYawMode() {
        return manualYawMode;
    }

    /** @return 当前模式被维持的角度（弧度） */
    public double getManualAngle() {
        return manualAngle;
    }

    /**
     * 切换手动平转模式。若已初始化，则以上一帧已钳制目标为基准换算状态，
     * 使切换瞬间下发的 yaw 目标保持连续。
     *
     * @param mode 新模式；null 或与当前相同则忽略
     */
    public void setManualYawMode(YawMode mode) {
        if (mode == null || mode == manualYawMode) {
            return;
        }
        manualYawMode = mode;
        if (manualInitialized) {
            rebaseManualAngle(yawController.getTargetYaw(), poseOrNull(), resolveGoal());
        }
    }

    /** RELATIVE → ABSOLUTE → GOAL → RELATIVE */
    public void cycleManualYawMode() {
        switch (manualYawMode) {
            case RELATIVE:
                setManualYawMode(YawMode.ABSOLUTE);
                break;
            case ABSOLUTE:
                setManualYawMode(YawMode.GOAL);
                break;
            default:
                setManualYawMode(YawMode.RELATIVE);
                break;
        }
    }

    /**
     * 手动模式：把角速度输入积分进当前模式被维持的角，再映射为平转目标。
     * GOAL 模式始终使用 {@link RobotPosition#getGoalPose()} 的当前球门。
     *
     * @param yawRate 目标角速度（弧度/秒，车体相对方向，逆时针为正）
     * @param pitch   俯仰舵机目标位置
     * @param speed   飞轮目标转速 (tick/s)
     * @param trigger 扳机是否释放
     * @return 平转到位且机构就绪（本侧是否具备发射条件）
     */
    public boolean updateManual(double yawRate, double pitch, int speed, boolean trigger) {
        aimSource = AimSource.MANUAL;
        gate.clear();

        double now = seconds();
        double dt = (lastManualTime == 0) ? 0.02 : (now - lastManualTime);
        lastManualTime = now;
        if (dt <= 0 || dt > 0.1) {
            // 首帧或长时间停顿：用标称周期，避免一次积分跳变
            dt = 0.02;
        }

        Pose2d pose = poseOrNull();
        Pose2d goal = resolveGoal();

        if (!manualInitialized) {
            // 用编码器实测角初始化，首帧目标 = 当前实际角度，避免上电瞬间猛转
            rebaseManualAngle(measuredYaw(), pose, goal);
            manualInitialized = true;
        }

        manualAngle += yawRate * dt;
        double yaw = clampManualAngle(pose, goal);
        manualYawTarget = yaw;

        boolean yawReady = yawController.update(yaw);
        boolean mechReady = shooter.update(speed, pitch, trigger);

        // 发射完成（扳机 true → false 的下降沿）→ 清空球道计数
        if (lastTrigger && !trigger) {
            resetBallCount();
        }
        lastTrigger = trigger;

        return yawReady && mechReady;
    }

    /** 发射结束：清空球道计数（无定位 / 无光电门时静默跳过） */
    private void resetBallCount() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition != null) {
            robotPosition.resetBallCount();
        }
    }

    /**
     * 当前模式下把"被维持角度"与车体相对 yaw 互相换算的加性基准：
     * 正变换 {@code out = wrap(manualAngle + offset)}，逆变换 {@code manualAngle = out − offset}。
     *
     * <p>返回 {@code null} 表示被维持量不是"相对 yaw 的平移"：RELATIVE 下被维持量本身就是
     * 相对 yaw（需要饱和而非折返），ABS/GOAL 缺定位时语义未知（只能折算输出、不回写）。
     */
    private Double manualOffset(Pose2d pose, Pose2d goal) {
        switch (manualYawMode) {
            case ABSOLUTE:
                return (pose != null) ? -pose.heading.toDouble() : null;
            case GOAL:
                return (pose != null && goal != null) ? goalBodyYaw(pose, goal) : null;
            default:
                return null;
        }
    }

    /** 以车体相对 yaw 为基准，按当前模式换算被维持的角度 */
    // 包私有而非 private：供同包单元测试直接验证正/逆变换（无行为差异）
    void rebaseManualAngle(double bodyYaw, Pose2d pose, Pose2d goal) {
        Double offset = manualOffset(pose, goal);
        manualAngle = (offset != null) ? bodyYaw - offset : bodyYaw;
    }

    /**
     * 把当前模式被维持的角度映射为可达的车体相对 yaw，返回值即本帧下发目标。
     *
     * <p>平转机械限位为本侧 ±{@code yawRange}（BIG → {@code bigYawRange}，
     * SMALL → {@code smallYawRange}），因此：
     * <ul>
     *   <li>REL：被维持量本身就是相对 yaw，必须<b>饱和钳制</b>；</li>
     *   <li>ABS / GOAL：先折算成相对 yaw，取 (-π, π] 内表示后钳制作为<b>输出</b>；
     *       被维持量只回写 2π 折算，<b>不吸收钳制量</b>（否则锁定朝向会被永久改写成限位方向）；</li>
     *   <li>ABS/GOAL 缺定位时只折算并钳制输出、不写回状态。</li>
     * </ul>
     *
     * @param pose 当前位姿；ABS/GOAL 模式缺失时退化为本侧 ±yawRange 钳制
     * @param goal 当前球门；GOAL 模式缺失时退化为本侧 ±yawRange 钳制
     * @return 本帧下发的车体相对 yaw（已钳制到本侧 ±yawRange）
     */
    double clampManualAngle(Pose2d pose, Pose2d goal) {
        double range = yawController.getYawRange();
        if (manualYawMode == YawMode.RELATIVE) {
            manualAngle = clampAngle(manualAngle, range);
            return manualAngle;
        }
        Double offset = manualOffset(pose, goal);
        if (offset == null) {
            return clampToRange(manualAngle, range);
        }
        double raw = manualAngle + offset;
        double out = clampToRange(raw, range);
        if (Double.isFinite(out)) {
            manualAngle = Vector2D.normalizeAngle(raw) - offset;
        }
        return out;
    }

    /** 饱和钳制到 ±range，不做 2π 折返（用于被维持量本身就是相对 yaw 的场景） */
    private static double clampAngle(double angle, double range) {
        double r = Math.abs(range);
        return Math.max(-r, Math.min(r, angle));
    }

    /**
     * 先把角度折算到 (-π, π]（硬限位行程内的唯一可达表示），再饱和钳制到 ±range。
     * <p>不叠加 2π 分支：分支值超出机械行程，钳制后得到的是错误方向。
     */
    private static double clampToRange(double angle, double range) {
        return clampAngle(Vector2D.normalizeAngle(angle), range);
    }

    /** @return 最近一次 update 之前直接用编码器实测的平转角（供首帧初始化） */
    private double measuredYaw() {
        return yawController.getMeasuredYaw();
    }

    private static Pose2d poseOrNull() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d pose = (robotPosition != null) ? robotPosition.getPose2d() : null;
        return isFinitePose(pose) ? pose : null;
    }

    /** @return {@link RobotPosition} 的当前球门；无定位或球门无效时为 null */
    private static Pose2d resolveGoal() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d goal = (robotPosition != null) ? robotPosition.getGoalPose() : null;
        return isFinitePose(goal) ? goal : null;
    }

    /** @return 位姿的 x/y/heading 是否均为有限值（防 EKF 数值异常污染整条控制链） */
    private static boolean isFinitePose(Pose2d pose) {
        return pose != null
                && Double.isFinite(pose.position.x)
                && Double.isFinite(pose.position.y)
                && Double.isFinite(pose.heading.toDouble());
    }

    /**
     * 本炮台指向球门两端点连线的角平分线方位（车体相对，弧度）。
     *
     * <p>退化（两端方向相反且法向无法确定）时保持上一帧有效方位；从未有有效值则把当前平转目标
     * <b>锁存</b>为基准，避免把球门方位错当成车头方向。
     *
     * <p><b>必须锁存，不能每帧回读 {@code getTargetYaw()}</b>：它正是本函数的返回值经
     * {@link #clampManualAngle} 钳制后的结果，每帧回读会形成正反馈。
     */
    double goalBodyYaw(Pose2d pose, Pose2d goal) {
        Vector2D turretPos = AimGeometry.shooterGroundPos(pose, relPos);
        double yaw = AimGeometry.bisectorToGoalYaw(pose, turretPos, goal,
                HypParams.GoalHalfWidthIn, FIELD_CENTER);
        if (!Double.isFinite(yaw)) {
            if (!Double.isFinite(lastGoalBodyYaw)) {
                lastGoalBodyYaw = yawController.getTargetYaw();
            }
            return lastGoalBodyYaw;
        }
        lastGoalBodyYaw = yaw;
        return yaw;
    }

    // ==================== 目标解算 ====================

    /** 单帧目标：本侧本帧应使用的飞轮速度与俯仰（发射、预载、保持共用同一类型） */
    private static final class Target {
        final int speed;
        final double pitch;

        Target(int speed, double pitch) {
            this.speed = speed;
            this.pitch = pitch;
        }
    }

    /**
     * 按自动瞄准规则决定本侧本帧目标。
     *
     * <p>分支顺序不可调整：强制释放 > 平转不可行（保持上一帧）> 允许发射（采用解算值）
     * > 预载。
     */
    private Target resolveTarget(Shooter.ShotSolution sol,
                                 boolean forceRelease, boolean allowFire, boolean preloadEnabled) {
        if (forceRelease) {
            return new Target(sol.speed, sol.pitch);
        }
        if (!autoYawFeasible) {
            return new Target(shooter.getTargetSpeed(), shooter.getTargetPitch());
        }
        if (allowFire && sol.rangeValid) {
            return new Target(autoFireSpeed(sol.speed), sol.pitch);
        }
        return preloadFor(sol, preloadEnabled);
    }

    /** 自动发射射速微调的允许幅度（tick/s）：超出即钳位，防止误输入 */
    private static final double AUTO_SPEED_TRIM_MAX = 150.0;

    /**
     * 自动发射目标转速 = 解算转速 + {@link HypParams#autoFireSpeedTrim}。
     *
     * <p>只作用于「自动瞄准解算 + 发射」这一条路径：预载转速由 {@link #preloadFor} 单独决定，
     * 不受影响；仰角与平转目标也不受影响。
     */
    private static int autoFireSpeed(int solvedSpeed) {
        double trim = HypParams.autoFireSpeedTrim;
        trim = Math.max(-AUTO_SPEED_TRIM_MAX, Math.min(AUTO_SPEED_TRIM_MAX, trim));
        return Math.max(0, solvedSpeed + (int) Math.round(trim));
    }

    /**
     * 预载目标：<b>预载开关只控制飞轮转速，俯仰始终按解算结果预载</b>。
     *
     * <ul>
     *   <li>近端（射程 &lt; minRange 或位于不可发射区）：取 {@code minRange} 处解算值；</li>
     *   <li>远端（射程 &gt; maxRange）：转速取 {@code preSpeedMax}，仰角取 {@code maxRange} 处解算值；</li>
     *   <li>区间内：转速 = min({@code sol.speed}, {@code preSpeedMax})，仰角 = {@code sol.pitch}。</li>
     * </ul>
     */
    private Target preloadFor(Shooter.ShotSolution sol, boolean preloadEnabled) {
        Shooter.Params params = shooter.getParams();
        double minRange = params.pitchCot.minRange;
        double maxRange = params.pitchCot.maxRange;
        if (autoInNoShootArea || sol.range < minRange) {
            Shooter.ShotSolution near = shooter.solveAtRange(sol.yaw, minRange);
            int speed = preloadEnabled ? Math.min(near.speed, params.preSpeedMax) : 0;
            return new Target(speed, near.pitch);
        }
        if (sol.range > maxRange) {
            Shooter.ShotSolution far = shooter.solveAtRange(sol.yaw, maxRange);
            int speed = preloadEnabled ? params.preSpeedMax : 0;
            return new Target(speed, far.pitch);
        }
        int speed = preloadEnabled ? Math.min(sol.speed, params.preSpeedMax) : 0;
        return new Target(speed, sol.pitch);
    }

    // ==================== 停止 / 遥测 ====================

    /** 停止炮台：平转停止输出（不写舵机），发射器停转并关闭扳机 */
    public void stop() {
        yawController.stop();
        shooter.stop();
        fireHoldTimeOverride = -1;

        aimSource = AimSource.NONE;
        autoYawFeasible = false;
        autoSolution = null;
        gate.clear();

        // 手动状态一并复位：下次进入手动时重新用实测角初始化
        manualInitialized = false;
        manualAngle = 0;
        lastManualTime = 0;
        // 同步扳机基准：stop() 已把扳机关闭，若不同步，
        // 下一次 update(trigger=false) 会产生假下降沿从而误清零球道计数
        lastTrigger = false;
    }

    /** 输出遥测（调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        yawController.setTelemetry();
        shooter.setTelemetry();

        if (aimSource == AimSource.MANUAL) {
            telemetry.addLine("-- " + name + " turret manual aim --");
            telemetry.addData(name + " Manual yaw mode", manualYawMode);
            telemetry.addData(name + " Manual angle (deg)", "%.1f", Math.toDegrees(manualAngle));
            telemetry.addData(name + " Manual yaw target (deg)", "%.1f",
                    Math.toDegrees(manualYawTarget));
        }

        if (aimSource == AimSource.AUTO) {
            telemetry.addLine("-- " + name + " turret auto aim --");
            telemetry.addData(name + " AutoYaw target (deg)", "%.1f", Math.toDegrees(autoYawTarget));
            telemetry.addData(name + " AutoYaw feasible", autoYawFeasible);
            telemetry.addData(name + " AutoYaw on target", yawController.isOnTarget());
            telemetry.addData(name + " Auto chassis aim", chassisAimMode);
            telemetry.addData(name + " Auto preload", autoPreloadEnabled);
            telemetry.addData(name + " Auto in no-shoot area", autoInNoShootArea);
            telemetry.addData(name + " Auto fired", gate.isFired());
            if (autoSolution != null) {
                telemetry.addData(name + " Auto range (in)", "%.1f", autoSolution.range);
                telemetry.addData(name + " Auto pitch", "%.3f", autoSolution.pitch);
                telemetry.addData(name + " Auto speed (tick/s)", autoSolution.speed);
            }
        }
    }
}
