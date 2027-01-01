package org.firstinspires.ftc.teamcode.OpModes.CompetitionOpmode;

import org.firstinspires.ftc.teamcode.utility.DpadStepper;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.OpModes.Tuning.TuningLogger;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 比赛主程序（TeleOp）的公共骨架：底盘 + 吃球 + 炮台（自动瞄准 / 手动瞄准）。
 *
 * <p>颜色相关的差异（默认停车位姿、车头瞄准的球门）由子类通过
 * {@link #defaultStopPose()} 与 {@link #aimGoal(boolean)} 提供。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>左摇杆 → 底盘平移；右摇杆 X → 底盘旋转</li>
 *   <li>LT / RT → 按住时车头指向由该扳机选择的球门（见 {@link #chassisAimGoal(boolean)}），
 *       松开恢复常规驾驶；<b>不改写炮台球门</b></li>
 *   <li>X → 切换无头模式；A（按住） → 底盘静止并采集视觉位姿，松开后用位姿均值重设定位
 *       （无有效视觉帧则不复位）；<b>A + LB + RB</b> → 视觉故障组合键（见下方「视觉复位」）</li>
 *   <li>LB → 吃球；松开瞬间先 0.16 s 双反转退球，再 0.04 s intake 正转回正；RB → 吐出</li>
 *   <li>Start（按下） → 切换铲子抬起 / 放下</li>
 * </ul>
 *
 * <p><b>视觉复位 / 关闭视觉</b>（应对 Limelight 被撞歪后持续给出错误位姿）：
 * <ul>
 *   <li>A（按住，不按其它键） → 底盘静止并采集 MT1 位姿，松开后：<b>视觉开启</b>时用均值
 *       {@link RobotPosition#ResetPoseTo}（按住期间没有有效视觉帧则不复位）；<b>视觉已关闭</b>时
 *       直接复位到本方 {@code ResetPoseRed/Blue}（视觉不可信，不能用均值）</li>
 *   <li><b>A + LB + RB（同时按下）</b> → 强制复位到本方 {@code ResetPoseRed/Blue}
 *       （不论有无视觉读数），并关闭视觉融合：此后 MT1 视觉位姿与 HIVE 抬升侧估计一律拒绝，
 *       球门保持最后一次有效选择，定位只靠里程计 + IMU</li>
 *   <li>视觉已关闭时再次 A + LB + RB，且按住期间采到了有效视觉位姿 → 复位到视觉均值并
 *       <b>重新开启</b>视觉融合；没有有效视觉读数则保持关闭且不复位</li>
 * </ul>
 *
 * <p><b>副控（gamepad2）</b>
 * <ul>
 *   <li>B（按下） → 切换 <b>自动瞄准 / 手动瞄准</b>，默认自动瞄准</li>
 *   <li>Y（自动瞄准，按下） → 切换预载开关；手动瞄准（按住） → 持续复制自动瞄准参数，
 *       松开后保持（俯仰/转速/平转），直到再次动摇杆或方向键</li>
 *   <li>自动瞄准：A（按住） → 允许发射（<b>两侧扳机各自锁存打开</b>：一次打开即保持到松开 A），
 *       同时持续刹车并停住底盘；会话内不满足就绪条件时不开扳机，送球一旦开始即保持
 *       （受撞中断后需已锁存侧重新就绪才恢复）；
 *       RB（A 发射会话内） → 强制打开两个扳机并立即送球；
 *       十字键 上/下 → 大球射速微调，左/右 → 小球射速微调（步长 {@link #autoSpeedTrimStep}，
 *       恒定叠加在模型解算转速上）；左摇杆 Y → 小球仰角微调，右摇杆 Y → 大球仰角微调
 *       （与手动同逻辑：速率积分、松手保持，速率 {@link #autoPitchTrimRatePerSec} 更小，
 *       恒定叠加在模型解算俯仰上）；叠加结果始终钳到有效区间（转速 [0, speedMax] / 仰角 [pitchMin, pitchMax]）；
 *       LB（按下） → 清空所有微调偏置（射速与仰角归零）</li>
 *   <li>X（按下） → 循环手动平转模式 RELATIVE → ABSOLUTE → GOAL（仅手动瞄准生效）</li>
 *   <li>手动瞄准：左摇杆 Y → 小球仰角<b>速率</b>，右摇杆 Y → 大球仰角<b>速率</b>（回中即停在当前角度）；
 *       左摇杆 X → <b>小球</b>平转角速度，右摇杆 X → <b>大球</b>平转角速度（两个炮台独立转动，回中停在当前角度）；
 *       十字键 上/下 → 大球转速步进，左/右 → 小球转速步进；A → 同时释放大球与小球扳机</li>
 * </ul>
 *
 * <p><b>扳机武装</b>：切模式（B）后必须先松开 A 再按下才允许发射 —— 手动路径的扳机不带就绪门控，
 * 若切换瞬间 A 仍按住，会在飞轮未转起来、俯仰未到位时立刻出扳机（空打）。启动时同理。
 *
 * <p><b>送球联动</b>：自动瞄准采用<b>扳机会话锁存</b>（{@link Turret#setTriggerLatched(boolean)}）：
 * 会话（A 按住且已武装）内扳机一旦打开就保持，不再反复开关扳机；送球在会话开始后等待
 * {@link #fireFeedDelaySec} <b>一次</b>，随后<b>一次成立即保持</b> ——
 * 会话内只要「已打开的扳机全部就绪」成立过一次，就一直 {@code setGiveBallWithIntake()}，
 * 每颗球造成的飞轮掉速、俯仰/平转重算都不再打断送球；
 * 即<b>只有底盘受撞移动（清除保持标志，恢复后需重新就绪）或会话结束才停止送球</b>
 * （两侧扳机都关闭时不送球，避免把球顶在关闭的闸门上）。
 * 扳机侧另有<b>发射资格滞回</b>：已锁存打开后，射程判据放宽
 * {@link Turret#fireRangeHysteresisIn}、平转可行性放宽 {@link Turret#fireYawHysteresisRad}，
 * 且需连续多帧失去资格才真正关扳机 —— 射程/指向恰在模型边界抖动时不会打断送球。
 * 扳机保持关闭的一侧球停在扳机上，不会被误发。期间忽略一操的吃球/吐出指令；
 * 发射停止后恢复一操控制（RB 吐出 &gt; LB 吃球 &gt; 均未按则停转）。
 * 手动瞄准仍按「扳机按住 + 延迟」送球。
 *
 * <p><b>受撞中断</b>（仅自动瞄准）：发射会话（A 按住且已武装）期间，若定位速度模长超过
 * {@link #impactSpeedThresholdInPerSec} 或角速度超过 {@link #impactOmegaThresholdRadPerSec}
 * （A 按住时底盘已强制刹车，此时报速度只可能是被撞/被推/被顶转），立即停止送球、扳机状态不动，
 * 并清除「送球已成立」标志；速度回落并持续静止 {@link #impactRecoverSec} 后，
 * 需已锁存扳机侧重新就绪（飞轮达速、俯仰到位）才恢复送球，且不再重复等待
 * {@link #fireFeedDelaySec}，炮台按新位姿重算的俯仰/转速自行跟踪。
 * 松开 A 则立即停止送球并关闭扳机。
 */
@Config
public abstract class TeleOpMainBase extends LinearOpMode {

    // ==================== 超参数（Dashboard 可调） ====================

    /** 手动瞄准：每次方向键步进的飞轮转速增量 (tick/s) */
    public static int speedStep = 100;
    /** 手动瞄准：长按方向键的连续步进周期（毫秒） */
    public static int repeatPeriodMs = 120;
    /** 手动瞄准：平转角速度上限（度/秒），摇杆满偏对应此速率 */
    public static double maxYawRateDegPerSec = 120.0;
    /** 手动瞄准：仰角舵机速率（行程/秒），摇杆满偏对应此速率（0→1 约 1.25 s） */
    public static double pitchRatePerSec = 0.8;
    /** 手动瞄准：仰角摇杆死区，|axis| 小于该值视为不动，避免松手后残余偏量导致缓慢漂移 */
    public static double pitchAxisDeadband = 0.08;

    /** 自动瞄准：十字键射速微调步长 (tick/s)（上/下大球、左/右小球，叠加在模型解算转速上） */
    public static int autoSpeedTrimStep = 25;
    /** 自动瞄准：摇杆 Y 仰角微调速率（行程/秒），与手动同逻辑但更小 */
    public static double autoPitchTrimRatePerSec = 0.2;

    /** 吸球长按结束后的「退球」阶段持续时长 (s)：transfer 反转、intake 反转 */
    public static double eatEndRetractSec = 0;
    /** 吸球长按结束后的「回正」阶段持续时长 (s)：intake 正转、transfer 停转 */
    public static double eatEndRecoverSec = 0;

    // ==================== 部件 ====================

    /**
     * 瞄准模式（供标定类 OpMode 复用：决定哪一侧允许发射）。
     * 主程序自动瞄准已固定两侧同时允许发射，不再使用本枚举切换。
     */
    public enum AimMode {
        /** 只允许大球发射（小球只预载） */
        BIG,
        /** 只允许小球发射（大球只预载） */
        SMALL,
        /** 两侧均可发射（默认） */
        BOTH
    }

    protected Chassis chassis;
    private Sweeper sweeper;
    protected Turret turretBig;
    protected Turret turretSmall;
    private ActionRunner actionRunner;

    private final TeamColor teamColor;

    // ==================== 手动瞄准运行时状态 ====================

    private int targetSpeedBig = 0;
    private int targetSpeedSmall = 0;
    private final DpadStepper vertical = new DpadStepper();
    private final DpadStepper horizontal = new DpadStepper();

    /**
     * 手动瞄准：当前仰角目标（舵机位置，行程 0~1）。
     *
     * <p>由摇杆速率积分推进、<b>松手保持</b>；旧实现把摇杆位置直接当舵机位置，
     * 回中即 0.5，导致无法停在任意角度、松手会跳回中点。
     */
    private double targetPitchBig = 0.5;
    private double targetPitchSmall = 0.5;
    /** 上一次手动仰角积分时刻 (s)；0 = 尚未建立，首帧用标称周期 */
    private double lastPitchTime = 0;

    /** true = 自动瞄准（炮台按定位解算），false = 手动瞄准（副控直接给定目标） */
    private boolean autoAim = false;
    /** 预载开关，仅自动瞄准生效；Y 切换 */
    private boolean preloadEnabled = true;

    // ==================== 自动瞄准微调运行时状态 ====================

    /** 自动瞄准：大球射速微调 (tick/s)，恒定叠加在模型解算转速上 */
    private int autoSpeedTrimBig = 0;
    /** 自动瞄准：小球射速微调 (tick/s)，恒定叠加在模型解算转速上 */
    private int autoSpeedTrimSmall = 0;
    /** 自动瞄准：大球仰角微调偏移（舵机位置），恒定叠加在模型解算俯仰上 */
    private double autoPitchTrimBig = 0.0;
    /** 自动瞄准：小球仰角微调偏移（舵机位置），恒定叠加在模型解算俯仰上 */
    private double autoPitchTrimSmall = 0.0;
    /** 自动瞄准仰角微调上一次积分时刻 (s)；0 = 尚未建立 */
    private double lastAutoPitchTrimTime = 0;
    private final DpadStepper autoVertical = new DpadStepper();
    private final DpadStepper autoHorizontal = new DpadStepper();

    // ==================== 发射参数 CSV 记录（子类按需开启） ====================

    /** 发射记录 CSV 表头（列序与 {@link #recordShotIfTriggered} 输出严格一致） */
    private static final String SHOT_LOG_HEADER =
            "t_s,mode,fired_big,fired_small,pitch_big,pitch_small,speed_big,speed_small,range_big,range_small";
    private final TuningLogger shotLogger = new TuningLogger();
    private boolean shotLoggingActive = false;
    private int shotRowCount = 0;
    private boolean prevTriggerBig = false;
    private boolean prevTriggerSmall = false;

    // ==================== 复位键运行时状态 ====================

    /** 复位键（P1 A）按住期间采集的有效视觉位姿；松开时取均值重设定位 */
    private final List<Pose2d> resetSamples = new ArrayList<>();
    /** 上一帧复位键是否按住，用于识别新一轮按住并清空样本 */
    private boolean prevResetHeld = false;
    /**
     * 本次按住 A 期间是否出现过「A + LB + RB」组合键。
     *
     * <p>松开 A 时两个肩键未必仍按着（人手先后松键），因此按「按过即记住」锁存：
     * 只要本轮按住期间三者同时成立过，松开时就走强制复位 / 恢复视觉分支。
     */
    private boolean resetComboSeen = false;
    /** 采样上限（超出丢最旧），避免长时间按住时样本无界增长 */
    private static final int resetSampleLimit = 1000;
    /**
     * 扳机"已武装"：切模式后必须先松开 A 再按下，才允许发射。
     *
     * <p>手动路径的扳机不带就绪门控（{@code Turret.updateManual} 直接 {@code setTrigger}），
     * 从自动切到手动时若 A 仍按住，会在飞轮未转起来、俯仰未到位时立刻释放扳机（空打/卡球）。
     * 初始为 false，因此按住 A 启动也不会立刻发射。
     */
    private boolean fireArmed = false;

    // ==================== 发射送球延迟 ====================

    /**
     * 发射时先打开扳机，延迟该时长后再启动送球（秒）；&lt;= 0 表示立即送球。
     * 延迟期间集球器停转，避免扳机尚未完全打开时球就顶上来。
     * 延迟按<b>送球会话</b>只计一次（自动瞄准 = A 会话，手动瞄准 = 扳机按住），
     * 会话中途的就绪抖动不再重新计时。
     */
    public static double fireFeedDelaySec = 0.3;
    /** 本次送球会话开始时刻 (s)，基于 getRuntime()；&lt; 0 表示当前不在送球会话中 */
    private double fireSessionStart = -1;
    /** 上一帧是否处于送球会话中，用于识别会话上升沿（自动/手动共用） */
    private boolean lastFeedSession = false;

    // ==================== 发射中受撞中断（仅自动瞄准） ====================

    /**
     * 底盘速度模长阈值 (in/s)。发射会话（A 按住）中超过该值即判定为「被撞而移动」，
     * 立即停止送球（扳机保持），避免继续用旧位姿算出的参数送球打偏。
     */
    public static double impactSpeedThresholdInPerSec = 6.0;
    /**
     * 底盘角速度阈值 (rad/s)。纯旋转推挤时线速度可能很小，但朝向一变旧位姿解算同样作废，
     * 因此与 {@link #impactSpeedThresholdInPerSec} 并列单独判定。
     */
    public static double impactOmegaThresholdRadPerSec = 0.6;
    /**
     * 受撞停止后需连续静止的确认时长 (s)。确认期间同样不送球；期满且无新撞击后
     * 按新位姿重算发射参数，机构重新到位（达速）即可直接送球。
     */
    public static double impactRecoverSec = 0.2;

    /** 最近一次判定受撞的时刻 (s)，基于 getRuntime()；< 0 表示本次发射会话内无受撞记录 */
    private double lastImpactTime = -1;
    /** 本帧送球是否被受撞/静止确认扣留（仅遥测用） */
    private boolean impactBlockingNow = false;
    /**
     * 本次送球会话内「送球已成立」标志：自动瞄准下一旦满足（延迟到 + 已锁存 + 就绪）
     * 即置真并保持到会话结束，此后只有底盘移动（受撞）才停送球，飞轮掉速 / 俯仰与平转
     * 重算都不再打断送球；受撞时清除，恢复后需重新满足就绪条件才继续送球。
     */
    private boolean feedLatched = false;

    /** 上一帧 GP1.LB 是否按住，用于检测吸球长按结束 */
    private boolean lastEatHeld = false;
    /** 吸球结束退球/回正状态：true 时处于两阶段序列中（用截止时刻区分阶段） */
    private boolean eatEndRetractActive = false;
    /** 吸球结束退球阶段的截止时刻 (s)，基于 getRuntime() */
    private double eatEndRetractUntil = 0.0;
    /** 吸球结束回正阶段的截止时刻 (s)，基于 getRuntime() */
    private double eatEndRecoverUntil = 0.0;

    protected TeleOpMainBase(TeamColor teamColor) {
        this.teamColor = teamColor;
    }

    /** 无持久化位姿时使用的默认停车位姿 */
    protected abstract Pose2d defaultStopPose();

    /**
     * GP1 LT / RT 对应的车头瞄准球门。
     *
     * <p>颜色映射与副控（GP2）的球门选择一致：红方 LT = AudienceDown、RT = AudienceUp，
     * 蓝方相反。各子类按自身颜色返回对应球门。
     *
     * @param leftTrigger true = 左扳机 (LT)，false = 右扳机 (RT)
     */
    protected abstract Pose2d aimGoal(boolean leftTrigger);

    /**
     * 车头瞄准目标：由 GP1 LT / RT 直接选择，规则与 GP2 的球门选择一致。
     *
     * <p>本方法<b>不修改</b> {@link RobotPosition#getGoalPose()}，也不调用
     * {@link RobotPosition#setManualGoalDown(boolean)}；它只影响按住扳机期间的车头朝向，
     * 便于操作手临时转动底盘，而炮台/共享球门保持原选择。
     *
     * @param leftTrigger true = 左扳机 (LT)，false = 右扳机 (RT)
     * @return 车头瞄准目标
     */
    protected Pose2d chassisAimGoal(boolean leftTrigger) {
        return aimGoal(leftTrigger);
    }

    /**
     * 启动后、进入主循环前的一次性初始化钩子（默认空实现）。
     *
     * <p>子类可在此执行视觉位姿校准、炮台就地零位等操作；方法返回后立即进入正常
     * TeleOp 主循环。校准期间应保持底盘静止。可能因 {@code sleep} 抛中断异常。
     */
    protected void onStartCalibration() throws InterruptedException {
    }

    /**
     * 复位键（GP1 A）松开、但按住期间没有采到任何有效视觉位姿时的处理方式。
     *
     * @return true（默认）= 保持当前融合定位不变（不调用 {@link RobotPosition#ResetPoseTo}）；
     *         false = 回退到本方 {@code ResetPoseRed/Blue} 起始位姿。
     *         <b>无视觉输入不复位</b>是默认行为：视觉失效时定位只会更差，不应被拽回起点。
     */
    protected boolean keepPoseWhenNoVisionOnReset() {
        return true;
    }

    /**
     * 是否启用「每次发射参数 CSV 记录」（默认关闭）。
     *
     * <p>返回 true 时：启动校准结束后在 Robot Controller 外部存储创建
     * {@code tuning/shots_<red|blue>_<时间戳>.csv}，每次任一侧扳机由关到开记录一行
     * （时间、瞄准模式、两侧当前下发的俯仰/转速目标与射程），程序结束时刷盘关闭；
     * 可在 Robot Controller 的 Files 或通过 {@code adb pull} 取出。
     */
    protected boolean logShotsToCsv() {
        return false;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // ---- 读回自动阶段结束时刻持久化的机器状态作为初始位姿 ----
        Pose2d storedPose = RobotStateStore.loadPose();
        Pose2d initPose = (storedPose != null) ? storedPose : defaultStopPose();

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, initPose, true);
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);
        // TeleOp 自动瞄准采用扳机会话锁存：一次打开即保持到松开 A，就绪抖动只影响能否开始送球
        turretBig.setTriggerLatched(true);
        turretSmall.setTriggerLatched(true);
        // init 阶段不下发任何舵机/电机指令：炮台状态由构造器复位，首次 update 才开始驱动

        telemetry.setMsTransmissionInterval(20);

        waitForStart();

        // 子类可在此做一次启动校准（视觉均值 / 炮台零位），默认空
        onStartCalibration();

        shotLoggingActive = logShotsToCsv();
        if (shotLoggingActive) {
            shotLogger.start(hardwareMap.appContext,
                    "shots_" + (teamColor == TeamColor.BLUE ? "blue" : "red"), SHOT_LOG_HEADER);
        }

        while (opModeIsActive()) {
            // ======== 球道计数方向：由 Sweeper 依据实际下发的电机指令自动设置 ========
            // 不再按主控按键推断（发射期间送球联动会把电机改成 setGiveBall，
            // 按键状态与实际指令会不一致）。RobotPosition.update() 早于本帧的
            // sweeper.update()，因此本帧采样使用上一帧的指令方向，滞后 1 帧（20 ms）。

            RobotPosition.getInstance().update();

            // ======== 复位键（P1 A）：按住静止并采集视觉位姿，松开应用均值 ========
            // stop 只登记请求，零速与刹车由随后的 chassis.update() 下发；
            // 采样使用本帧 update() 后的最新 MT1 位姿，可用判据与全仓视觉一致。
            boolean resetHeld = gamepad1.a;
            if (resetHeld) {
                if (!prevResetHeld) {
                    resetSamples.clear();   // 新一轮按住：丢弃上次残留
                    resetComboSeen = false;
                }
                // 视觉故障组合键：A + LB + RB 同时按住即锁存，松手顺序不影响判定
                if (gamepad1.left_bumper && gamepad1.right_bumper) {
                    resetComboSeen = true;
                }
                chassis.stop(true);
                MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
                if (mt1.isValid()) {
                    if (resetSamples.size() >= resetSampleLimit) {
                        resetSamples.remove(0);
                    }
                    resetSamples.add(mt1.getPose());
                }
            }
            prevResetHeld = resetHeld;

            // ======== P1：底盘 ========
            // 自动瞄准按住 A 时持续刹车：stop 只登记请求，硬件统一下发在 chassis.update() 内；
            // update 看到停止请求会下发零速并放下刹车。手动瞄准不受影响。
            if (autoAim && gamepad2.a) {
                chassis.stop(true);
            }
            // 功率限制：按住 GP1 左摇杆登记"本帧请求解除"（是否真的解除由 Chassis 按电压判定）
            chassis.setBoostRequested(gamepad1.left_stick_button);
            if (gamepad1.left_trigger > 0.5) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, chassisAimGoal(true));
            } else if (gamepad1.right_trigger > 0.5) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, chassisAimGoal(false));
            } else {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
            }

            if (gamepad1.xWasReleased()) {
                chassis.exchangeUseNoHeadMode();
            }

            if (gamepad1.aWasReleased()) {
                RobotPosition position = RobotPosition.getInstance();
                boolean hasVision = !resetSamples.isEmpty();
                boolean visionOn = position.isVisionFusionEnabled();
                if (resetComboSeen) {
                    // ---- 视觉故障组合键（A + LB + RB）：视觉开关 ----
                    if (visionOn) {
                        // 视觉开启：不论有无视觉读数，强制回到本方 ResetPose 并关闭视觉闭环
                        position.ResetPoseTo(teamResetPose());
                        position.setVisionFusionEnabled(false);
                    } else if (hasVision) {
                        // 视觉已关闭：有视觉读数才复位到均值并重新开启视觉闭环
                        position.ResetPoseTo(computeMeanPose(resetSamples));
                        position.setVisionFusionEnabled(true);
                    }
                    // 已关闭且无有效视觉读数：保持关闭，不复位
                } else if (!visionOn) {
                    // 视觉已关闭：视觉位姿不可信，普通复位键直接回到本方 ResetPose
                    // （要恢复视觉只能走上面的组合键）
                    position.ResetPoseTo(teamResetPose());
                } else if (hasVision) {
                    // 视觉开启：用按住期间的视觉均值重设定位
                    position.ResetPoseTo(computeMeanPose(resetSamples));
                } else if (!keepPoseWhenNoVisionOnReset()) {
                    // 视觉开启但无有效视觉 → 只有子类显式要求时才回退到本方 ResetPose（默认不复位）
                    position.ResetPoseTo(teamResetPose());
                }
                // 视觉开启且无有效视觉读数（默认）：沿用当前融合定位
                resetSamples.clear();
                resetComboSeen = false;
            }

            // ======== P1：吃球 ========
            // 吃球/吐出指令统一在炮台更新后按"发射优先"的优先级下发（见下方送球联动），
            // 保证发射期间一操指令不会覆盖供球。

            // ======== P2：炮台 ========
            if (gamepad2.bWasReleased()) {
                autoAim = !autoAim;
                // 切模式必须解除扳机武装：手动路径没有就绪门控，切换瞬间若 A 仍按住会直接开扳机
                fireArmed = false;
                if (!autoAim) {
                    // 进入手动时把仰角目标对齐当前已下发值，首帧不产生舵机跳变
                    targetPitchBig = turretBig.getShooter().getTargetPitch();
                    targetPitchSmall = turretSmall.getShooter().getTargetPitch();
                    lastPitchTime = 0;
                } else {
                    // 进入自动时重置微调积分计时，避免首帧积分跳变
                    lastAutoPitchTrimTime = 0;
                }
            }
            // A 松开过一次才重新武装：启动时与每次切模式后都要求重按
            if (!gamepad2.a) {
                fireArmed = true;
            }
            boolean fireKey = gamepad2.a && fireArmed;
            // 自动瞄准发射会话（A 按住且已武装）：扳机锁存、受撞检测与 RB「中途强制送球」都以它为界，
            // 松开 A 会话即结束 —— 立即停送球并关扳机（锁存随之清除）。
            boolean fireSession = autoAim && fireKey;

            // 自动瞄准人工微调：十字键射速、摇杆 Y 仰角（仅自动瞄准时更新）
            if (autoAim) {
                updateAutoTrims();
            }
            // 微调偏移每帧下发给两个炮台，由 Turret 叠加到模型解上并钳到有效区间
            turretBig.setAutoTrims(autoSpeedTrimBig, autoPitchTrimBig);
            turretSmall.setAutoTrims(autoSpeedTrimSmall, autoPitchTrimSmall);

            if (autoAim && gamepad2.yWasReleased()) {
                preloadEnabled = !preloadEnabled;
            }
            if (gamepad2.xWasReleased()) {
                turretBig.cycleManualYawMode();
                turretSmall.cycleManualYawMode();
            }

            // 手动瞄准按住 Y：持续复制自动瞄准的发射参数（平转/俯仰/转速），松开后保持，
            // 直到操作手再次动摇杆或方向键（手动路径本身是"速率积分 + 步进"语义，不改动即保持）
            boolean assistHeld = !autoAim && gamepad2.y;

            // 扳机键：自动瞄准用 RB 强制释放；手动瞄准用 A（已武装）同时释放两个扳机
            boolean readyBig;
            boolean readySmall;
            if (assistHeld) {
                readyBig = turretBig.updateAutoAssist();
                readySmall = turretSmall.updateAutoAssist();
                syncManualTargetsFromTurret();
            } else if (autoAim) {
            // 自动瞄准：A 按住即允许发射（同时刹车，见 P1 底盘段）；两侧扳机各自锁存：
            // 一次打开即保持到松开 A；送球同样一次成立即保持，只有底盘移动或松开 A 才停送球
            // （见下方送球联动）。
                // RB 在会话内强制打开（无视就绪，但仍要求指向可达且射程在模型有效区间内）
                boolean forceRelease = fireSession && gamepad2.right_bumper;
                readyBig = turretBig.update(fireKey, preloadEnabled, forceRelease);
                readySmall = turretSmall.update(fireKey, preloadEnabled, forceRelease);
            } else {
                boolean[] ready = updateManualTurret(fireKey);
                readyBig = ready[0];
                readySmall = ready[1];
            }
            if (shotLoggingActive) {
                recordShotIfTriggered(autoAim);
            }

            // ======== 送球联动：扳机锁存 → 就绪后一次成立即保持，发射期间忽略一操 ========
            // 自动瞄准采用扳机会话锁存（Turret.setTriggerLatched）：A 会话内扳机打开后保持，
            // 送球一旦成立也保持 —— 此后只有底盘移动（受撞）或会话结束才停送球。
            // 手动瞄准的扳机就是已武装的 fireKey 本身。
            // 供球优先级最高；发射停止后恢复一操控制（RB 吐出 > LB 吃球 > 停转）。
            boolean firing = autoAim
                    ? (turretBig.isFiring() || turretSmall.isFiring())
                    : (!assistHeld && fireKey);
            double now = getRuntime();

            // ---- 自动瞄准：发射会话中的底盘受撞检测 ----
            // A 按住期间底盘已被强制刹车，此时定位仍报出明显速度/角速度只可能是被撞、被推或被顶转。
            // 撞一下位姿就变了：旧位姿算出的平转/俯仰/转速全部作废，必须先停送球，
            // 等静止确认且机构按新位姿重新就绪后再恢复送球。
            boolean impactedNow = false;
            if (fireSession) {
                double speed = chassisSpeedMagnitude();
                double turnRate = chassisTurnRate();
                if ((Double.isFinite(speed) && speed > impactSpeedThresholdInPerSec)
                        || (Double.isFinite(turnRate) && turnRate > impactOmegaThresholdRadPerSec)) {
                    lastImpactTime = now;
                    impactedNow = true;
                }
            }
            boolean impactHold = fireSession
                    && (impactedNow || (lastImpactTime > 0
                        && (now - lastImpactTime) < Math.max(0.0, impactRecoverSec)));
            impactBlockingNow = impactHold;
            // 撞后位姿已变：作废「送球已成立」标志，恢复时必须重新满足「已锁存侧全部就绪」，
            // 避免在炮台按新位姿回转/俯仰的途中继续出球打偏。
            if (impactedNow) {
                feedLatched = false;
            }

            // 送球会话：自动瞄准 = A 会话（扳机锁存），手动瞄准 = 扳机按住。
            // 开扳机延迟按会话只计一次：中途的就绪/受撞中断不会让延迟重新计时。
            boolean feedSession = autoAim ? fireSession : firing;
            if (feedSession && !lastFeedSession) {
                fireSessionStart = now;
            }
            if (!feedSession) {
                fireSessionStart = -1;
                lastImpactTime = -1;      // 会话结束：清空受撞状态，下一段发射重新判定
                feedLatched = false;      // 会话结束：送球保持标志复位
            }
            lastFeedSession = feedSession;

            boolean feeding = feedSession
                    && (now - fireSessionStart) >= Math.max(0.0, fireFeedDelaySec)
                    && !impactHold;
            if (autoAim) {
                // 就绪条件只决定「第一次送球」能否开始：保持关闭的一侧球停在扳机上，不会被误发；
                // 超程/指向不可达的一侧不会锁存，因此不会拖住另一侧的正常发射。
                boolean latchedAny = turretBig.isFiring() || turretSmall.isFiring();
                boolean latchedAllReady = (!turretBig.isFiring() || readyBig)
                        && (!turretSmall.isFiring() || readySmall);
                if (feeding && latchedAny && latchedAllReady) {
                    feedLatched = true;
                }
                // 一次成立即保持：每颗球的飞轮掉速、俯仰/平转重算都不再打断送球；
                // 受撞会清除该标志（见上），恢复后须重新就绪才继续送球。
                feeding = feeding && feedLatched;
                // RB（会话内）：立刻强制送球，无视受撞扣留与开扳机延迟
                if (fireSession && gamepad2.right_bumper) {
                    feeding = true;
                }
            }
            // 吸球长按结束：前 eatEndRetractSec（默认 0.16 s）transfer/intake 双反转退球，
            // 随后 eatEndRecoverSec（默认 0.06 s）intake 正转回正、transfer 停转
            boolean eatHeld = gamepad1.left_bumper;
            if (lastEatHeld && !eatHeld) {
                // 停止时若 transfer 正在反转，退球阶段扣减已经反转的时长，避免反转叠加把球吐出
                double alreadyReversed = sweeper.getTransferReverseElapsedSec();
                eatEndRetractActive = true;
                eatEndRetractUntil = now + Math.max(0.0, eatEndRetractSec - alreadyReversed);
                eatEndRecoverUntil = eatEndRetractUntil + eatEndRecoverSec;
            }
            lastEatHeld = eatHeld;
            if (eatEndRetractActive && now >= eatEndRecoverUntil) {
                eatEndRetractActive = false;
            }
            if (firing) {
                eatEndRetractActive = false;   // 发射优先
                if (feeding) {
                    sweeper.setGiveBallWithIntake();
                } else {
                    sweeper.setStop();         // 扳机已开，等待开扳机延迟 / 受撞静止确认后再送球
                }
            } else if (gamepad1.right_bumper) {
                eatEndRetractActive = false;   // 手动输出优先
                sweeper.setOutput();
            } else if (eatHeld) {
                eatEndRetractActive = false;   // 重新按住吸球：立即离开退球状态
                sweeper.setEat();
            } else if (eatEndRetractActive) {
                if (now < eatEndRetractUntil) {
                    sweeper.setEatEndRetract();
                } else {
                    sweeper.setEatEndRecover();
                }
            } else {
                sweeper.setStop();
            }

            // Start（按下）：切换铲子抬起 / 放下（当前为抬起则放下，否则抬起）
            if (gamepad1.startWasPressed()) {
                if (sweeper.isShovelUp()) {
                    sweeper.setShovelDown();
                } else {
                    sweeper.setShovelUp();
                }
            }

            // ======== 更新 & 遥测 ========
            // ActionRunner.update() 自带一次 Dashboard 场地图发送；TeleOp 平时没有 Action，
            // 每帧调用会与下方 packet 重复发送（后发覆盖先发，位姿历史轨迹也画不出来）。
            // 因此只在确有 Action 待执行/执行中时才推进它。
            if (actionRunner.isBusy()) {
                actionRunner.update();
            }
            // 球道计数：光电门采样已在 RobotPosition.update() 内完成，
            // 满球停吸由 Sweeper 依据 getBallCount() 判定
            sweeper.update();

            // 手动清空放在满球停吸判定之后，保持「计数 → 停吸 → 手动清空」的帧内顺序
            if (gamepad1.bWasPressed()) {
                RobotPosition.getInstance().resetBallCount();
            }

            telemetry.addData("Team", teamColor == TeamColor.BLUE ? "BLUE" : "RED");
            telemetry.addData("useNoHeadMode", chassis.getUseNoHeadMode());
            telemetry.addData("Aim mode", autoAim ? "AUTO" : "MANUAL");
            if (autoAim) {
                telemetry.addData("Preload", preloadEnabled ? "ON" : "OFF");
                telemetry.addData("Auto trim speed big / small (tick/s)", "%d / %d",
                        autoSpeedTrimBig, autoSpeedTrimSmall);
                telemetry.addData("Auto trim pitch big / small", "%.3f / %.3f",
                        autoPitchTrimBig, autoPitchTrimSmall);
                // 自动瞄准当前下发的目标（已叠加微调并钳到有效区间）
            }
            // 车头与炮台共用的球门（单一来源，便于操作手确认"打的是哪一个门"）
            Pose2d sharedGoal = RobotPosition.getInstance().getGoalPose();
            telemetry.addData("Aim goal side", RobotPosition.getInstance().isGoalDown()
                    ? "AUDIENCE_DOWN" : "AUDIENCE_UP");
            telemetry.addData("Fire ready big", readyBig);
            telemetry.addData("Fire ready small", readySmall);
            if (autoAim) {
                telemetry.addData("Chassis speed (in/s)", "%.1f", chassisSpeedMagnitude());
                telemetry.addData("Impact hold (feed paused)", impactBlockingNow);
            }
            if (shotLoggingActive) {
                telemetry.addData("Shot CSV rows", shotRowCount);
                telemetry.addData("Shot CSV path", shotLogger.getPath());
            }

            //chassis.telemetry();
            //sweeper.setTelemetry();
            if (autoAim) {
                telemetry.addData("Auto target speed big / small (tick/s)", "%d / %d",
                        turretBig.getShooter().getTargetSpeed(), turretSmall.getShooter().getTargetSpeed());
                telemetry.addData("Auto target pitch big / small", "%.3f / %.3f",
                        turretBig.getShooter().getTargetPitch(), turretSmall.getShooter().getTargetPitch());
                telemetry.addData("Auto target yaw big / small (deg)", "%.1f / %.1f",
                        Math.toDegrees(turretBig.yawController.getTargetYaw()),
                        Math.toDegrees(turretSmall.yawController.getTargetYaw()));
            }
            if (!autoAim) {
                telemetry.addLine("--- manual targets ---");
                telemetry.addData("Manual assist (Y)", assistHeld ? "COPY AUTO" : "idle");
                telemetry.addData("Manual yaw mode", turretBig.getManualYawMode());
                telemetry.addData("Target speed big (tick/s)", targetSpeedBig);
                telemetry.addData("Target speed small (tick/s)", targetSpeedSmall);
                telemetry.addData("Target pitch big / small", "%.3f / %.3f", targetPitchBig, targetPitchSmall);
                //telemetry.addData("Pitch rate (travel/s)", "%.2f", pitchRatePerSec);
                //telemetry.addData("speedStep", speedStep);
            }

            telemetry.addData("Pose X", "%.2f in", RobotPosition.getInstance().getX());
            telemetry.addData("Pose Y", "%.2f in", RobotPosition.getInstance().getY());
            telemetry.addData("Pose Theta", "%.2f deg", Math.toDegrees(RobotPosition.getInstance().getTheta()));
            telemetry.addData("Reset vision samples", resetSamples.size());
            telemetry.addData("Reset combo (A+LB+RB)", resetComboSeen);
            telemetry.addData("Vision fusion (Limelight)",
                    RobotPosition.getInstance().isVisionFusionEnabled() ? "ON" : "DISABLED");
            telemetry.addData("Fire armed (A re-press)", fireArmed);
            //turretBig.setTelemetry();
            //turretSmall.setTelemetry();

            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), RobotPosition.getInstance().getPose2d());
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }

        // stop 只登记请求，零速与刹车由 update() 下发（帧外补一次零速）
        chassis.stop();
        chassis.update(0, 0, 0);
        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();
        if (shotLoggingActive) {
            shotLogger.close();
        }
    }

    /**
     * 闸机检测：任一侧扳机由「关」变「开」时记录一行发射参数。
     *
     * <p>两侧同帧释放只写一行；若一侧先释放、另一侧随后释放，则各写一行，
     * 由 {@code fired_big / fired_small} 标明本行对应的释放侧。
     */
    private void recordShotIfTriggered(boolean autoMode) {
        boolean trigBig = turretBig.getShooter().isTriggerOpen();
        boolean trigSmall = turretSmall.getShooter().isTriggerOpen();
        boolean risingBig = trigBig && !prevTriggerBig;
        boolean risingSmall = trigSmall && !prevTriggerSmall;
        prevTriggerBig = trigBig;
        prevTriggerSmall = trigSmall;
        if (!risingBig && !risingSmall) {
            return;
        }
        Shooter bigShot = turretBig.getShooter();
        Shooter smallShot = turretSmall.getShooter();
        double rangeBig = autoMode ? turretBig.getAutoRange() : manualGoalRange(Turret.RelPosBig);
        double rangeSmall = autoMode ? turretSmall.getAutoRange() : manualGoalRange(Turret.RelPosSmall);
        shotLogger.log(String.format(Locale.US, "%.3f,%s,%d,%d,%.3f,%.3f,%d,%d,%.2f,%.2f",
                getRuntime(), autoMode ? "AUTO" : "MANUAL",
                risingBig ? 1 : 0, risingSmall ? 1 : 0,
                bigShot.getTargetPitch(), smallShot.getTargetPitch(),
                bigShot.getTargetSpeed(), smallShot.getTargetSpeed(),
                rangeBig, rangeSmall));
        shotRowCount++;
    }

    /**
     * 手动模式的射程口径：发射器地面投影到当前球门中心的直线距离。
     * 自动模式下使用 {@link Turret#getAutoRange()}（模型实际使用的射程）。
     */
    private static double manualGoalRange(Vector2D relPos) {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null) {
            return Double.NaN;
        }
        Pose2d pose = robotPosition.getPose2d();
        Pose2d goal = robotPosition.getGoalPose();
        if (pose == null || goal == null) {
            return Double.NaN;
        }
        return AimGeometry.rangeTo(AimGeometry.shooterGroundPos(pose, relPos), goal);
    }

    /**
     * 自动瞄准人工微调（仅自动瞄准每帧调用）。
     *
     * <ul>
     *   <li>十字键 上/下 → 大球射速微调，左/右 → 小球射速微调，步长 {@link #autoSpeedTrimStep}；</li>
     *   <li>摇杆 Y（左 → 小球，右 → 大球）→ 仰角偏移速率积分（与手动同逻辑、松手保持），
     *       速率 {@link #autoPitchTrimRatePerSec}，恒定叠加在模型解算俯仰上。</li>
     * </ul>
     *
     * <p>射速微调钳在 [-speedMax, +speedMax]，叠加后由 {@link Turret#setAutoTrims} 再钳到
     * [0, speedMax]；仰角偏移按「模型解 + 偏移」不越出机械行程 [pitchMin, pitchMax] 反钳，
     * 防止边界处持续累积。
     */
    private void updateAutoTrims() {
        // GP2.LB（按下）：清空所有微调偏置（射速与仰角归零）
        if (gamepad2.leftBumperWasPressed()) {
            autoSpeedTrimBig = 0;
            autoSpeedTrimSmall = 0;
            autoPitchTrimBig = 0.0;
            autoPitchTrimSmall = 0.0;
        }
        int v = autoVertical.step(gamepad2.dpad_down, gamepad2.dpad_up, repeatPeriodMs);
        int h = autoHorizontal.step(gamepad2.dpad_left, gamepad2.dpad_right, repeatPeriodMs);
        int maxBig = Shooter.BIG_PARAMS.flywheel.speedMax;
        int maxSmall = Shooter.SMALL_PARAMS.flywheel.speedMax;
        autoSpeedTrimBig = clamp(autoSpeedTrimBig + v * autoSpeedTrimStep, -maxBig, maxBig);
        autoSpeedTrimSmall = clamp(autoSpeedTrimSmall + h * autoSpeedTrimStep, -maxSmall, maxSmall);

        double now = getRuntime();
        double dt = (lastAutoPitchTrimTime == 0) ? 0.02 : (now - lastAutoPitchTrimTime);
        lastAutoPitchTrimTime = now;
        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }
        autoPitchTrimSmall = stepAutoPitchTrim(autoPitchTrimSmall, -gamepad2.left_stick_y, dt,
                turretSmall.getAutoPitch(),
                Shooter.SMALL_PARAMS.pitchMin, Shooter.SMALL_PARAMS.pitchMax);
        autoPitchTrimBig = stepAutoPitchTrim(autoPitchTrimBig, -gamepad2.right_stick_y, dt,
                turretBig.getAutoPitch(),
                Shooter.BIG_PARAMS.pitchMin, Shooter.BIG_PARAMS.pitchMax);
    }

    /**
     * 自动瞄准仰角微调的单步积分：逻辑同 {@link #stepPitch}，但速率用
     * {@link #autoPitchTrimRatePerSec} 且结果是叠加在模型解上的<b>偏移</b>。
     *
     * @param current    当前偏移（舵机位置）
     * @param axis       摇杆量（上推为正；小于 {@link #pitchAxisDeadband} 视为不动）
     * @param dt         帧间隔 (s)
     * @param modelPitch 当前模型解算俯仰（无解算时为 NaN）
     * @param lo         机械行程下限
     * @param hi         机械行程上限
     * @return 新偏移（保证 modelPitch + 偏移 不越出 [lo, hi]）
     */
    private static double stepAutoPitchTrim(double current, double axis, double dt,
                                            double modelPitch, double lo, double hi) {
        double input = (Math.abs(axis) < pitchAxisDeadband) ? 0.0 : axis;
        double next = current + input * autoPitchTrimRatePerSec * dt;
        if (input != 0.0) {
            if (Double.isFinite(modelPitch)) {
                next = Math.max(lo - modelPitch, Math.min(hi - modelPitch, next));
            } else {
                next = Math.max(lo - hi, Math.min(hi - lo, next));
            }
        }
        return next;
    }

    /**
     * 底盘速度模长 (in/s)，取自本帧 {@link RobotPosition#update()} 的定位速度估计
     * （Pinpoint / 融合定位；模长与坐标系选择无关）。
     *
     * @return 速度模长；RobotPosition 未初始化或速度非法时为 NaN
     */
    private static double chassisSpeedMagnitude() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null || robotPosition.currentVelocity2d == null) {
            return Double.NaN;
        }
        double vx = robotPosition.currentVelocity2d.linearVel.x;
        double vy = robotPosition.currentVelocity2d.linearVel.y;
        if (!Double.isFinite(vx) || !Double.isFinite(vy)) {
            return Double.NaN;
        }
        return Math.hypot(vx, vy);
    }

    /**
     * 底盘角速度绝对值 (rad/s)，取自本帧 {@link RobotPosition#update()} 的定位速度估计。
     *
     * <p>与 {@link #chassisSpeedMagnitude()} 并列使用：被顶转时线速度可能很小，
     * 但朝向一变旧位姿解算同样作废，仅靠线速度会漏判。
     *
     * @return 角速度绝对值；RobotPosition 未初始化或角速度非法时为 NaN
     */
    private static double chassisTurnRate() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null || robotPosition.currentVelocity2d == null) {
            return Double.NaN;
        }
        double omega = robotPosition.currentVelocity2d.angVel;
        return Double.isFinite(omega) ? Math.abs(omega) : Double.NaN;
    }

    /**
     * 本方固定的起始位姿（{@code HypParams.ResetPoseRed / ResetPoseBlue}）。
     *
     * <p>视觉故障组合键（A + LB + RB）强制复位时使用：不论当前视觉读数如何，
     * 直接把定位拉回该已知位姿。
     *
     * @return 本方 ResetPose
     */
    private Pose2d teamResetPose() {
        return teamColor == TeamColor.BLUE ? HypParams.ResetPoseBlue : HypParams.ResetPoseRed;
    }

    /**
     * 视觉位姿均值：位置取算术平均，朝向取圆周平均（atan2(Σsin, Σcos)），避免 ±π 跨界错误。
     *
     * @param samples 非空的有效视觉位姿列表
     * @return 均值位姿
     */
    private static Pose2d computeMeanPose(List<Pose2d> samples) {
        double sumX = 0;
        double sumY = 0;
        double sumSin = 0;
        double sumCos = 0;
        for (Pose2d p : samples) {
            sumX += p.position.x;
            sumY += p.position.y;
            double heading = p.heading.toDouble();
            sumSin += Math.sin(heading);
            sumCos += Math.cos(heading);
        }
        int n = samples.size();
        return new Pose2d(sumX / n, sumY / n, Math.atan2(sumSin, sumCos));
    }

    /**
     * 手动瞄准：与 {@code TurretManualTest} 相同的控制方式，直接给定 yaw / 仰角 / 转速 / 扳机。
     *
     * @param fireKey 扳机键（同时释放大球与小球）
     * @return {大球是否具备发射条件, 小球是否具备发射条件}
     */
    private boolean[] updateManualTurret(boolean fireKey) {
        // ---- 仰角：摇杆速率积分、松手保持（与平转/转速同一手感）----
        // 旧实现把摇杆位置直接映射成舵机位置：回中 = 0.5，既停不住也调不细，
        // 且松手瞬间会从中点弹回。改为"推着走"后，摇杆回中即停在当前角度。
        double now = getRuntime();
        double dt = (lastPitchTime == 0) ? 0.02 : (now - lastPitchTime);
        lastPitchTime = now;
        if (dt <= 0 || dt > 0.1) {
            // 首帧或长时间停顿：用标称周期，避免一次积分跳变
            dt = 0.02;
        }
        targetPitchSmall = stepPitch(targetPitchSmall, -gamepad2.left_stick_y, dt,
                Shooter.SMALL_PARAMS.pitchMin, Shooter.SMALL_PARAMS.pitchMax);
        targetPitchBig = stepPitch(targetPitchBig, -gamepad2.right_stick_y, dt,
                Shooter.BIG_PARAMS.pitchMin, Shooter.BIG_PARAMS.pitchMax);
        double pitchSmall = targetPitchSmall;
        double pitchBig = targetPitchBig;
        // 平转：左摇杆 X → 小球，右摇杆 X → 大球（与仰角的左右分配一致，两个炮台独立转动）。
        // 推右（axis = +1）→ 顺时针，对应负角速度；摇杆回中即停在当前角度。
        double yawRateSmall = -gamepad2.left_stick_x * Math.toRadians(maxYawRateDegPerSec);
        double yawRateBig = -gamepad2.right_stick_x * Math.toRadians(maxYawRateDegPerSec);

        // ---- 十字键步进飞轮目标转速 ----
        int v = vertical.step(gamepad2.dpad_down, gamepad2.dpad_up, repeatPeriodMs);
        int h = horizontal.step(gamepad2.dpad_left, gamepad2.dpad_right, repeatPeriodMs);
        targetSpeedBig = clamp(targetSpeedBig + v * speedStep, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
        targetSpeedSmall = clamp(targetSpeedSmall + h * speedStep, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);

        // ---- 扳机：按住释放（A 同时释放大球与小球，需已武装）----
        boolean readyBig = turretBig.updateManual(yawRateBig, pitchBig, targetSpeedBig, fireKey);
        boolean readySmall = turretSmall.updateManual(yawRateSmall, pitchSmall, targetSpeedSmall, fireKey);
        return new boolean[]{readyBig, readySmall};
    }

    /**
     * 手动瞄准按住 Y 辅助期间，把自动解算已下发的发射参数同步为手动目标。
     *
     * <p>松开 Y 后手动路径继续使用这些目标（俯仰/转速原样保持；平转由
     * {@link Turret#updateManual} 以实测角重新初始化，停住当前自动指向），
     * 直到操作手再次推仰角/平转摇杆或按方向键步进转速。
     * 解算无效（无定位 / 平转超限）时保留原手动目标，避免被安全分支的姿态覆盖。
     */
    private void syncManualTargetsFromTurret() {
        if (turretBig.isAutoAimReady()) {
            targetPitchBig = turretBig.getShooter().getTargetPitch();
            targetSpeedBig = turretBig.getShooter().getTargetSpeed();
        }
        if (turretSmall.isAutoAimReady()) {
            targetPitchSmall = turretSmall.getShooter().getTargetPitch();
            targetSpeedSmall = turretSmall.getShooter().getTargetSpeed();
        }
    }

    /**
     * 仰角的单步积分：摇杆偏量 × {@link #pitchRatePerSec} × dt，并钳到机械行程。
     *
     * @param current 当前舵机目标位置
     * @param axis    摇杆量（上推为正；小于 {@link #pitchAxisDeadband} 视为不动）
     * @param dt      帧间隔 (s)
     * @param lo      机械行程下限
     * @param hi      机械行程上限
     * @return 新目标位置
     */
    private static double stepPitch(double current, double axis, double dt, double lo, double hi) {
        double input = (Math.abs(axis) < pitchAxisDeadband) ? 0.0 : axis;
        double next = current + input * pitchRatePerSec * dt;
        return Math.max(lo, Math.min(hi, next));
    }

    private static int clamp(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** 方向键步进器见 {@link DpadStepper} */
}
