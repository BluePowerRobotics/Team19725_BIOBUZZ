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
 * 单侧炮台控制器：一个发射器 + 一个平转舵机。
 *
 * <p><b>机械结构</b>：大球与小炮台为两个独立实例，分别由
 * {@link Side#BIG} / {@link Side#SMALL} 区分；每个实例各持有一个
 * {@link Shooter}（飞轮 + 俯仰舵机 + 扳机舵机）与一个 {@link YawController}
 * （平转舵机直写 + 行程时间开环位置估计）。
 *
 * <p><b>自动瞄准</b>：每个炮台恒指向"该炮台位置 → 球门两端点"两条方向的角平分线
 * （两端点方向夹角 180° 时取垂直于球门线段、指向场地中心所在半侧的方向），射程取沿该
 * 平分线到球门前沿 {@code x = goal.x} 的距离；是否允许发射由上层传入的 {@code allowFire}
 * 决定，上层用两个实例分别控制大球/小球。
 */
@Config
public class Turret {

    /** 炮台侧别 */
    public enum Side {
        BIG,
        SMALL
    }

    // ==================== 超参数 ====================

    /** 大球发射器旋转中心在地面的投影，在相对坐标系中的坐标（英寸） */
    public static Vector2D RelPosBig = new Vector2D(-2.362, -4.173);

    /** 小球发射器旋转中心在地面的投影，在相对坐标系中的坐标（英寸） */
    public static Vector2D RelPosSmall = new Vector2D(-2.362, 4.567);

    /** 自动发射时扳机的最短连续释放时间 (秒)；仅保持窗口模式（自动阶段）生效，锁存模式不使用 */
    public static double fireHoldTime = 0.15;

    /**
     * 锁存模式下"已打开后"射程资格的放宽量 (in)。
     *
     * <p>射程恰在 {@code minRange / maxRange} 边界时，定位噪声会让
     * {@link Shooter.ShotSolution#rangeValid} 逐帧翻转。已锁存发射时把判据放宽该值，
     * 配合 {@link TriggerGate} 的多帧容限，保证"一次达到发射条件即持续送球"，
     * 不会因为边界抖动把球顶在刚关上的闸门上。
     */
    public static double fireRangeHysteresisIn = 2.0;

    /** 锁存模式下"已打开后"平转可行性判据的放宽量 (rad)，作用同 {@link #fireRangeHysteresisIn} */
    public static double fireYawHysteresisRad = Math.toRadians(2.0);

    /** 场地中心：平分线 180°退化时用于选择半侧 */
    private static final Vector2D FIELD_CENTER = new Vector2D(0, 0);

    /** 自动阶段由上层 Action 临时指定的扳机保持时长 (秒)；<= 0 表示使用全局 fireHoldTime */
    private double fireHoldTimeOverride = -1;

    /**
     * true = 扳机锁存模式（TeleOp 自动瞄准）：一次发射会话内扳机打开后保持，
     * 中途就绪抖动只影响上层能否开始送球（送球开始后不再打断）、不再关扳机
     * （见 {@link TriggerGate#updateLatched}）。
     * 自动阶段保持 false，继续使用 {@link #fireHoldTime} 的保持窗口语义。
     */
    private boolean triggerLatched = false;

    // ==================== 器件名 ====================

    private static final String BIG_MOTOR = "shooterBig";
    private static final String BIG_PITCH_SERVO = "pitchBig";
    private static final String BIG_TRIGGER_SERVO = "triggerBig";

    private static final String SMALL_MOTOR = "shooterSmall";
    private static final String SMALL_PITCH_SERVO = "pitchSmall";
    private static final String SMALL_TRIGGER_SERVO = "triggerSmall";

    // ==================== 部件 ====================

    public final Side side;
    public final YawController yawController;
    public final Shooter shooter;

    private final Telemetry telemetry;

    // ==================== 自动瞄准运行时状态 ====================

    private AimSource aimSource = AimSource.NONE;

    private enum AimSource { NONE, AUTO, MANUAL }

    /** 最近一次解算的平转目标（弧度，(-π, π]，未钳制） */
    private double autoYawTarget = 0;
    /** 最近一次解算的平转目标是否在 ±yawRange 内 */
    private boolean autoYawFeasible = true;
    /** 最近一次预载是否开启 */
    private boolean autoPreloadEnabled = true;
    /** 上一帧未叠加人工微调的模型目标（平转不可行时用于保持，避免微调被逐帧重复叠加） */
    private Target lastModelTarget;
    /** 最近一次解算结果；RobotPosition 不可用或首帧退化时为 null */
    private Shooter.ShotSolution autoSolution;
    /** 底盘瞄准模式：true 时平转目标恒为 0（由底盘旋转瞄准） */
    private boolean chassisAimMode = false;
    /** 自动瞄准射速微调（tick/s）：恒定叠加在模型解算转速上 */
    private int autoSpeedTrim = 0;
    /** 自动瞄准仰角微调偏移（舵机位置）：恒定叠加在模型解算俯仰上 */
    private double autoPitchTrim = 0.0;
    /** 本实例的扳机状态机 */
    private final TriggerGate gate = new TriggerGate();

    // ==================== 手动平转模式（供遥测） ====================

    /** 手动平转模式：决定手动摇杆速率积分所维持的量 */
    public enum YawMode {
        /** 维持相对朝向 */
        RELATIVE,
        /** 维持绝对朝向（场地坐标系方向） */
        ABSOLUTE,
        /** 维持与球门夹角（相对球门方位的偏差） */
        GOAL
    }

    private YawMode manualYawMode = YawMode.RELATIVE;
    /** 当前模式被维持的角度（弧度） */
    private double manualAngle = 0;
    private boolean manualInitialized = false;
    private double lastManualTime = 0;
    private double manualYawTarget = 0;
    /** 最近一次可解的球门方位（车体相对，弧度）；NaN = 尚无有效值 */
    private double lastGoalBodyYaw = Double.NaN;
    /** 手动模式上一帧扳机状态，用于检测发射完成下降沿 */
    private boolean lastTrigger = false;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Side side) {
        this.side = (side != null) ? side : Side.BIG;
        this.telemetry = telemetry;
        if (this.side == Side.BIG) {
            this.shooter = new Shooter(hardwareMap, telemetry,
                    BIG_MOTOR, BIG_PITCH_SERVO, BIG_TRIGGER_SERVO, Shooter.BIG_PARAMS);
        } else {
            this.shooter = new Shooter(hardwareMap, telemetry,
                    SMALL_MOTOR, SMALL_PITCH_SERVO, SMALL_TRIGGER_SERVO, Shooter.SMALL_PARAMS);
        }
        this.yawController = new YawController(hardwareMap, telemetry, this.side);
        // 初始化只复位内部状态，不向舵机/电机下发指令，避免 init 阶段炮台动作
        resetState();
    }

    public Side getSide() {
        return side;
    }

    /** @return 侧别名（"Big" / "Small"），用于遥测键前缀 */
    public String getName() {
        return side == Side.BIG ? "Big" : "Small";
    }

    public Shooter getShooter() {
        return shooter;
    }

    private Vector2D relPos() {
        return side == Side.BIG ? RelPosBig : RelPosSmall;
    }

    // ==================== update ====================

    /**
     * 手动直驱（按侧拆分）：设置目标平转、俯仰、飞轮转速与扳机。
     *
     * @return 平转到位且机构（飞轮+俯仰）到位
     */
    public boolean update(double yaw, double pitch, int speed, boolean trigger) {
        aimSource = AimSource.NONE;
        clearAutoFireState();

        boolean yawReady = yawController.update(yaw);
        boolean mechReady = shooter.update(speed, pitch, trigger);

        if (lastTrigger && !trigger) {
            resetBallCount();
        }
        lastTrigger = trigger;

        return yawReady && mechReady;
    }

    /** 收纳（复位）姿态：平转朝车头 0 rad、压到机械行程最低、飞轮停转、扳机关闭 */
    public boolean updateStow() {
        return update(0.0, shooter.getParams().pitchMax, 0, false);
    }

    /**
     * 手动阶段起始姿态的俯仰舵机位置：与 {@code TeleOpMainBase} 里
     * {@code targetPitchBig / targetPitchSmall} 的初值 0.5 一致（松杆不动时炮台就停在这里）。
     */
    public static double MANUAL_START_PITCH = 0.5;

    /**
     * 复位到<b>手动阶段起始姿态</b>：平转朝车头 0 rad、俯仰回到
     * {@link #MANUAL_START_PITCH}（超出该侧机械行程时钳到 {@code pitchMax}）、飞轮停转、扳机关闭。
     *
     * <p>与 {@link #updateStow()} 的区别只在俯仰：收纳姿态压到行程最低（大球 1.0），
     * 本姿态停在手动开局的中位（0.5），便于比赛结束瞬间切到 TeleOp 时手感与姿态一致。
     */
    public boolean updateManualStartPose() {
        double pitch = Math.min(MANUAL_START_PITCH, shooter.getParams().pitchMax);
        return update(0.0, pitch, 0, false);
    }

    /**
     * 自动瞄准（单侧）：按平分线解算平转，按规则驱动机构与扳机。
     *
     * @param allowFire   是否允许发射（否则按预载规则驱动机构）
     * @param preload     是否启用预载
     * @param forceRelease 是否强制打开扳机（保持窗口模式：无视就绪与平转可行性；
     *                     锁存模式：仍需会话有效、指向可达且射程在模型有效区间内）
     * @return 本侧当前是否具备发射条件
     */
    public boolean update(boolean allowFire, boolean preload, boolean forceRelease) {
        return updateAuto(allowFire, preload, forceRelease, false);
    }

    /** 自动参数辅助：按自动瞄准解算并下发，扳机恒关 */
    public boolean updateAutoAssist() {
        return updateAuto(true, true, false, true);
    }

    private boolean updateAuto(boolean allowFire, boolean preload,
                               boolean forceRelease, boolean triggerInhibit) {
        aimSource = AimSource.AUTO;
        autoPreloadEnabled = preload;
        lastTrigger = false;
        manualInitialized = false;

        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d pose = (robotPosition != null) ? robotPosition.getPose2d() : null;
        RobotPosition.FieldZone zone = RobotPosition.FieldZone.MIDDLE;
        Vector2D turretPos = null;
        Pose2d goal = null;
        if (isFinitePose(pose)) {
            // 每个炮台按自身发射器地面投影的场地绝对 x 独立分区、独立选门
            turretPos = AimGeometry.shooterGroundPos(pose, relPos());
            zone = RobotPosition.zoneForX(turretPos.getX());
            goal = robotPosition.getGoalPoseForZone(zone);
        }
        if (!isFinitePose(pose) || !isFinitePose(goal)) {
            autoSolution = null;
            autoYawTarget = yawController.getTargetYaw();
            autoYawFeasible = false;
            lastModelTarget = null;
            gate.clear();

            yawController.update(autoYawTarget);
            shooter.update(0, shooter.getMaxPitch(), false);
            return false;
        }
        boolean middleZone = (zone == RobotPosition.FieldZone.MIDDLE);

        double targetYaw = AimGeometry.bisectorToGoalYaw(pose, turretPos, goal,
                HypParams.GoalHalfWidthIn, FIELD_CENTER);

        // 预载投影射程：发射器沿 x 投影到所选球门侧射区边缘（x = ±zoneEdgeXIn，同 y）后到球门的直线距离
        double preloadRange = preloadProjectionRange(goal, turretPos.getY());

        Shooter.ShotSolution sol;
        // 本帧是否存在可用解（平转与射程都有限）。只有"解出来了但恰好在区间边界外"
        // 才允许走锁存滞回；退化/无解帧不算，避免持续无解时扳机永远不关。
        boolean aimSolvable;
        if (middleZone) {
            // 中间区：平转按实际定位指向 HIVE/手动选定球门；预载由投影射程解算
            if (!Double.isFinite(targetYaw) || !Double.isFinite(preloadRange)) {
                autoYawTarget = yawController.getTargetYaw();
                autoYawFeasible = false;
                sol = shooter.solve(pose, goal, relPos());
                aimSolvable = false;
            } else {
                autoYawTarget = targetYaw;
                autoYawFeasible = Math.abs(autoYawTarget) <= YawController.yawRange;
                sol = shooter.solveAtRange(targetYaw, preloadRange);
                aimSolvable = true;
            }
        } else {
            // 射区（含 ±zoneEdgeXIn 边界）：与分区逻辑引入前完全一致
            double range = AimGeometry.rangeAlongRayToX(turretPos,
                    pose.heading.toDouble() + targetYaw, goal.position.x);
            if (!Double.isFinite(targetYaw) || !Double.isFinite(range)) {
                autoYawTarget = yawController.getTargetYaw();
                autoYawFeasible = false;
                sol = (autoSolution != null) ? autoSolution
                        : shooter.solve(pose, goal, relPos());
                aimSolvable = false;
            } else {
                autoYawTarget = targetYaw;
                autoYawFeasible = Math.abs(autoYawTarget) <= YawController.yawRange;
                sol = shooter.solveAtRange(targetYaw, range);
                aimSolvable = true;
            }
        }
        if (chassisAimMode) {
            autoYawTarget = 0;
            autoYawFeasible = true;
        }
        autoSolution = sol;

        boolean yawReady = yawController.update(autoYawTarget);

        // 中间区绝对禁止释放扳机（含 RB 强制释放）；射区仍按原有逻辑
        boolean permitFire = !middleZone;
        boolean triggerOn = !triggerInhibit && permitFire;
        Target target;
        if (middleZone) {
            Shooter.Params preParams = shooter.getParams();
            int preloadSpeed = preload ? Math.min(sol.speed, preParams.preSpeedMax) : 0;
            target = new Target(preloadSpeed, sol.pitch);
        } else {
            target = resolveTarget(shooter, sol,
                    triggerOn && forceRelease, triggerOn && allowFire, preload, preloadRange);
        }
        // 记录未叠加人工微调的模型目标：平转不可行分支用它保持，避免微调被逐帧重复叠加
        lastModelTarget = target;
        // 人工微调：恒定叠加在模型解上，并始终钳到有效区间
        // （转速 [0, speedMax]，俯仰 [pitchMin, pitchMax]）
        Shooter.Params params = shooter.getParams();
        int speedMax = (params.flywheel != null) ? params.flywheel.speedMax : Integer.MAX_VALUE;
        int trimmedSpeed = Math.max(0, Math.min(speedMax, target.speed + autoSpeedTrim));
        double trimmedPitch = Math.max(params.pitchMin,
                Math.min(params.pitchMax, target.pitch + autoPitchTrim));
        boolean mechReady = shooter.updateMechanisms(trimmedSpeed, trimmedPitch);

        boolean canFire = permitFire && autoYawFeasible && yawReady && mechReady && sol.rangeValid;
        if (triggerLatched) {
            // 锁存模式（TeleOp）：一次打开即保持，就绪抖动只影响上层能否开始送球；
            // 射程超模 / 指向不可达视为「无发射资格」。但已经锁存打开后判据要带滞回
            // （放宽 fireRangeHysteresisIn / fireYawHysteresisRad），否则射程或平转恰在
            // 有效区间边界时会被定位噪声逐帧翻转 → 扳机关闭、锁存作废、送球被夹断。
            // TriggerGate 内部再叠加多帧容差，只有"持续"失去资格才真正关闭。
            boolean latchedOpen = gate.isFired();
            boolean rangeOk = sol.rangeValid
                    || (latchedOpen && aimSolvable && Double.isFinite(sol.range)
                        && sol.range >= params.pitchCot.minRange - fireRangeHysteresisIn
                        && sol.range <= params.pitchCot.maxRange + fireRangeHysteresisIn);
            boolean yawOk = autoYawFeasible
                    || (latchedOpen && aimSolvable
                        && Math.abs(autoYawTarget) <= YawController.yawRange + fireYawHysteresisRad);
            gate.updateLatched(triggerOn && forceRelease, triggerOn && allowFire,
                    yawOk && rangeOk, canFire);
        } else {
            double nowSec = seconds();
            double holdSec = fireHoldTimeOverride > 0 ? fireHoldTimeOverride : fireHoldTime;
            gate.update(triggerOn && forceRelease, triggerOn && allowFire,
                    autoYawFeasible, canFire,
                    autoYawFeasible && yawReady && sol.rangeValid, nowSec, holdSec);
        }
        shooter.setTrigger(gate.isFired());

        if (gate.justClosed()) {
            resetBallCount();
        }
        return canFire;
    }

    // ==================== 瞄准模式 / 底盘瞄准 ====================

    /** @return 最近一次自动解算是否可用于参数辅助 */
    public boolean isAutoAimReady() {
        return autoYawFeasible && autoSolution != null;
    }

    /**
     * 设置自动瞄准的人工微调（恒定叠加在模型解算结果上）。
     *
     * @param speedTrim 射速偏移 (tick/s)，叠加后钳到 [0, speedMax]
     * @param pitchTrim 俯仰偏移（舵机位置），叠加后钳到 [pitchMin, pitchMax]
     */
    public void setAutoTrims(int speedTrim, double pitchTrim) {
        autoSpeedTrim = speedTrim;
        autoPitchTrim = Double.isFinite(pitchTrim) ? pitchTrim : 0.0;
    }

    /** @return 最近一次自动解算的模型俯仰（未叠加微调）；无解算结果时为 NaN */
    public double getAutoPitch() {
        return (autoSolution != null) ? autoSolution.pitch : Double.NaN;
    }

    /** @return 最近一次自动解算的射程（英寸，未叠加微调）；无解算结果时为 NaN */
    public double getAutoRange() {
        return (autoSolution != null) ? autoSolution.range : Double.NaN;
    }

    /** 临时指定扳机保持时长（秒）；<= 0 恢复全局 fireHoldTime */
    public void setFireHoldTimeOverride(double seconds) {
        fireHoldTimeOverride = seconds > 0 ? seconds : -1;
    }

    /**
     * 切换扳机锁存模式：true 时一次发射会话内扳机打开后保持到会话结束，
     * 期间转速/俯仰/平转的就绪抖动只影响上层能否开始送球（开始后不打断），不再反复开关扳机。
     *
     * @param latched true = 锁存（TeleOp 自动瞄准）；false = 保持窗口（自动阶段）
     */
    public void setTriggerLatched(boolean latched) {
        triggerLatched = latched;
        gate.setLatched(latched);
    }

    public void setChassisAimMode(boolean enabled) {
        chassisAimMode = enabled;
    }

    public boolean isChassisAimMode() {
        return chassisAimMode;
    }

    // ==================== 手动平转（速率控制） ====================

    public YawMode getManualYawMode() {
        return manualYawMode;
    }

    public double getManualAngle() {
        return manualAngle;
    }

    /** @return 自动瞄准下本帧本侧扳机是否处于释放状态 */
    public boolean isFiring() {
        return gate.isFired();
    }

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
     *
     * @param yawRate 目标角速度（弧度/秒，车体相对方向，逆时针为正）
     * @param pitch   俯仰舵机位置
     * @param speed   目标飞轮转速 (tick/s)
     * @param trigger 扳机是否释放
     * @return 平转到位且机构到位
     */
    public boolean updateManual(double yawRate, double pitch, int speed, boolean trigger) {
        aimSource = AimSource.MANUAL;
        clearAutoFireState();

        double now = seconds();
        double dt = (lastManualTime == 0) ? 0.02 : (now - lastManualTime);
        lastManualTime = now;
        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }

        Pose2d pose = poseOrNull();
        Pose2d goal = resolveGoal();

        if (!manualInitialized) {
            // 用指令角初始化：舵机位置控制，指令位置即当前保持位置 → 不会中途反向猛转
            rebaseManualAngle(commandedYaw(), pose, goal);
            manualInitialized = true;
        }

        manualAngle += yawRate * dt;
        double yaw = clampManualAngle(pose, goal);
        manualYawTarget = yaw;

        boolean yawReady = yawController.update(yaw);
        boolean mechReady = shooter.update(speed, pitch, trigger);

        if (lastTrigger && !trigger) {
            resetBallCount();
        }
        lastTrigger = trigger;

        return yawReady && mechReady;
    }

    private void resetBallCount() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition != null) {
            robotPosition.resetBallCount();
        }
    }

    private void clearAutoFireState() {
        gate.clear();
        lastModelTarget = null;
    }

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

    void rebaseManualAngle(double bodyYaw, Pose2d pose, Pose2d goal) {
        Double offset = manualOffset(pose, goal);
        manualAngle = (offset != null) ? bodyYaw - offset : bodyYaw;
    }

    double clampManualAngle(Pose2d pose, Pose2d goal) {
        double range = YawController.yawRange;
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

    private static double clampAngle(double angle, double range) {
        return Math.max(-range, Math.min(range, angle));
    }

    private static double clampToRange(double angle, double range) {
        return clampAngle(Vector2D.normalizeAngle(angle), range);
    }

    /**
     * 当前平转的**指令角**（车体相对，rad），即最近一次下发给平转舵机的目标。
     *
     * <p>手动模式首帧用它初始化被维持量：舵机是位置控制，指令位置即舵机当前保持的位置，
     * 因此"目标 = 指令角"意味着炮台**继续朝原目标走**而不会中途反向；
     * 若改用按行程时间推算的估计角，平转途中切换手动会让炮台反向回摆。
     */
    private double commandedYaw() {
        return yawController.getTargetYaw();
    }

    private static Pose2d poseOrNull() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d pose = (robotPosition != null) ? robotPosition.getPose2d() : null;
        return isFinitePose(pose) ? pose : null;
    }

    private static Pose2d resolveGoal() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        Pose2d goal = (robotPosition != null) ? robotPosition.getGoalPose() : null;
        return isFinitePose(goal) ? goal : null;
    }

    private static boolean isFinitePose(Pose2d pose) {
        return pose != null
                && Double.isFinite(pose.position.x)
                && Double.isFinite(pose.position.y)
                && Double.isFinite(pose.heading.toDouble());
    }

    /** 本炮台指向球门两端点角平分线的车体相对方位角（GOAL 手动模式用） */
    double goalBodyYaw(Pose2d pose, Pose2d goal) {
        double yaw = AimGeometry.bisectorToGoalYaw(pose,
                AimGeometry.shooterGroundPos(pose, relPos()), goal,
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

    /** 单帧目标：本发射器本帧应使用的飞轮速度与俯仰 */
    private static final class Target {
        final int speed;
        final double pitch;

        Target(int speed, double pitch) {
            this.speed = speed;
            this.pitch = pitch;
        }
    }

    private Target resolveTarget(Shooter shooter, Shooter.ShotSolution sol,
                                 boolean forceRelease, boolean allowFire, boolean preloadEnabled,
                                 double preloadRange) {
        if (forceRelease) {
            // 强制释放与正常发射共用射速微调，避免同一距离下两条路径的飞轮目标来回跳变
            return new Target(autoFireSpeed(sol.speed), sol.pitch);
        }
        if (!autoYawFeasible) {
            return (lastModelTarget != null) ? lastModelTarget
                    : new Target(shooter.getTargetSpeed(), shooter.getTargetPitch());
        }
        if (allowFire && sol.rangeValid) {
            return new Target(autoFireSpeed(sol.speed), sol.pitch);
        }
        return preloadFor(shooter, sol, preloadEnabled, preloadRange);
    }

    private static final double AUTO_SPEED_TRIM_MAX = 150.0;

    private static int autoFireSpeed(int solvedSpeed) {
        double trim = HypParams.autoFireSpeedTrim;
        trim = Math.max(-AUTO_SPEED_TRIM_MAX, Math.min(AUTO_SPEED_TRIM_MAX, trim));
        return Math.max(0, solvedSpeed + (int) Math.round(trim));
    }

    /** 预载投影射程：发射器沿 x 投影到所选球门侧射区边缘（x = ±zoneEdgeXIn，同 y）后到球门的直线距离 */
    private static double preloadProjectionRange(Pose2d goal, double turretY) {
        double edgeX = (goal.position.x >= 0) ? HypParams.zoneEdgeXIn : -HypParams.zoneEdgeXIn;
        return Math.hypot(goal.position.x - edgeX, goal.position.y - turretY);
    }

    private Target preloadFor(Shooter shooter, Shooter.ShotSolution sol, boolean preloadEnabled,
                              double preloadRange) {
        Shooter.Params params = shooter.getParams();
        double minRange = params.pitchCot.minRange;
        double maxRange = params.pitchCot.maxRange;
        if (sol.range < minRange) {
            // 与中间区统一采用投影射程预载（投影点比发射器更靠近球门，该距离恒 ≤ 实际射程，
            // 解算内部再钳到 minRange）
            double nearRange = Double.isFinite(preloadRange) ? preloadRange : minRange;
            Shooter.ShotSolution near = shooter.solveAtRange(sol.yaw, nearRange);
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

    /** 停止炮台：平转清状态，发射器停转并关闭扳机 */
    public void stop() {
        yawController.stop();
        shooter.stop();
        resetState();
    }

    /** 仅复位内部状态，不向任何硬件下发指令（供初始化与 {@link #stop()} 共用） */
    private void resetState() {
        fireHoldTimeOverride = -1;

        aimSource = AimSource.NONE;
        autoYawFeasible = false;
        autoSolution = null;
        lastModelTarget = null;
        gate.clear();

        manualInitialized = false;
        manualAngle = 0;
        manualYawTarget = 0;
        lastManualTime = 0;
        lastGoalBodyYaw = Double.NaN;
        lastTrigger = false;
    }

    /** 输出遥测（调用方需自行 telemetry.update()） */
    public void setTelemetry() {
        String p = getName() + " ";
        yawController.setTelemetry();
        shooter.setTelemetry();

        if (aimSource == AimSource.MANUAL) {
            telemetry.addLine("-- " + p + "turret manual aim --");
            telemetry.addData(p + "Manual yaw mode", manualYawMode);
            telemetry.addData(p + "Manual angle (deg)", "%.1f", Math.toDegrees(manualAngle));
            telemetry.addData(p + "Manual yaw target (deg)", "%.1f", Math.toDegrees(manualYawTarget));
        }

        if (aimSource == AimSource.AUTO) {
            telemetry.addLine("-- " + p + "turret auto aim --");
            telemetry.addData(p + "AutoYaw target (deg)", "%.1f", Math.toDegrees(autoYawTarget));
            telemetry.addData(p + "AutoYaw feasible", autoYawFeasible);
            telemetry.addData(p + "AutoYaw on target", yawController.isOnTarget());
            telemetry.addData(p + "Auto preload", autoPreloadEnabled);
            telemetry.addData(p + "Auto fired", gate.isFired());
            telemetry.addData(p + "Auto trim speed / pitch", "%d / %.3f", autoSpeedTrim, autoPitchTrim);
            if (autoSolution != null) {
                telemetry.addData(p + "Auto range (in)", "%.1f", autoSolution.range);
                telemetry.addData(p + "Auto pitch", "%.3f", autoSolution.pitch);
                telemetry.addData(p + "Auto speed (tick/s)", autoSolution.speed);
            }
        }
    }
}
