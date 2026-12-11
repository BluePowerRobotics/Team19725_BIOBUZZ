package org.firstinspires.ftc.teamcode.OpModes.CompetitionOpmode;

import org.firstinspires.ftc.teamcode.utility.DpadStepper;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Shooter;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

import java.util.ArrayList;
import java.util.List;

/**
 * 比赛主程序（TeleOp）的公共骨架：底盘 + 吃球 + 炮台（自动瞄准 / 手动瞄准）。
 *
 * <p>支持<b>双人模式</b>（GP1 底盘 + GP2 炮台，默认）与<b>单人模式</b>（GP1 一人操控全部）。
 * 用 <b>GP1 十字键↓</b>（边沿触发）翻转 {@link #singleOperatorMode} 切换两种模式。
 *
 * <p>颜色相关的差异（默认停车位姿、车头瞄准的球门）由子类通过
 * {@link #defaultStopPose()} 与 {@link #aimGoal(boolean)} 提供。
 *
 * <h3>双人模式</h3>
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>左摇杆 → 底盘平移；右摇杆 X → 底盘旋转</li>
 *   <li>LT / RT → 按住时车头指向由该扳机选择的球门（颜色映射与副控球门选择一致，
 *       见 {@link #chassisAimGoal(boolean)}），松开恢复常规驾驶；<b>不改写炮台球门</b></li>
 *   <li>X → 切换无头模式；A（按住） → 底盘静止并采集视觉位姿，松开后用位姿均值重设定位
 *       （期间无有效视觉帧时回退到本方 ResetPose）</li>
 *   <li>LB → 吃球；RB → 吐出；B → 重置球道计数</li>
 * </ul>
 *
 * <p><b>副控（gamepad2）</b>
 * <ul>
 *   <li>B（按下） → 切换 <b>自动瞄准 / 手动瞄准</b>，默认自动瞄准</li>
 *   <li>Y（自动瞄准，按下） → 切换预载开关；手动瞄准（按住） → 持续复制自动瞄准参数，
 *       松开后保持（俯仰/转速/平转），直到再次动摇杆或方向键</li>
 *   <li>LT / RT（按住） → 手动选择球门：红方 LT = AudienceDown、RT = AudienceUp，
 *       蓝方相反；MT1 非 MIDDLE 读数优先，无有效读数时保持本选择</li>
 *   <li>自动瞄准：十字键 左 / 右 / 上（按下） → 瞄准模式 小球 / 大球 / 共同（BOTH）；
 *       A（按住） → 允许发射，同时持续刹车并停住底盘；RB → 强制释放两个扳机</li>
 *   <li>X（按下） → 循环手动平转模式 RELATIVE → ABSOLUTE → GOAL（仅手动瞄准生效）</li>
 *   <li>手动瞄准：左摇杆 Y → 小球仰角<b>速率</b>，右摇杆 Y → 大球仰角<b>速率</b>（回中即停在当前角度）；
 *       左摇杆 X → 平转角速度（回中停在当前角度）；十字键 上/下 → 大球转速步进，
 *       左/右 → 小球转速步进；A → 同时释放大球与小球扳机</li>
 * </ul>
 *
 * <h3>单人模式（GP1 承担全部）</h3>
 * <ul>
 *   <li>十字键 ↓ → 切换单人/双人（切换时强制自动瞄准并清空长按状态）</li>
 *   <li>十字键 ↑ / ← / → → 自动瞄准模式 BOTH / SMALL / BIG（直接设定）</li>
 *   <li>左摇杆 → 平移；右摇杆 X → 旋转；X → 切换无头模式</li>
 *   <li>Y（按下） → 自动瞄准下翻转预载开关</li>
 *   <li>A（按住） → 底盘静止 + 视觉采样，松开均值复位（与双人一致）</li>
 *   <li>B（长按 ≥ {@link #singleOpBLongPressMs}） → 持续吐球，松手即停</li>
 *   <li>Start → 重置球道计数</li>
 *   <li>LT（按住） → 吸球 + 选择球门 + 车头瞄准球门；RT（按住） → 发射 + 选择球门</li>
 *   <li>LB / RB（长按 ≥ {@link #singleOpHiveHoldMs}） → 车头锁定瞄准 HIVE 左 / 右侧</li>
 * </ul>
 *
 * <p><b>扳机武装</b>：切模式（B）后必须先松开 A 再按下才允许发射 —— 手动路径的扳机不带就绪门控，
 * 若切换瞬间 A 仍按住，会在飞轮未转起来、俯仰未到位时立刻出扳机（空打）。启动时同理。
 * 单人模式同构：RT 必须先松开过一次才允许发射。
 *
 * <p><b>送球联动</b>：任一发射器释放扳机时，吃球器自动 {@code setGiveBall()} 向炮台送球，
 * 期间忽略吃球/吐出指令；发射停止后恢复常规控制
 * （双人：RB 吐出 &gt; LB 吃球 &gt; 停转；单人：B 长按吐球 &gt; LT 吸球 &gt; 停转）。
 */
@Config
public abstract class TeleOpMainBase extends LinearOpMode {

    private static final String TAG = "TeleOpMainBase";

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

    /**
     * 单人模式 B 键（吐球）长按触发阈值（毫秒）。
     *
     * <p>单人模式下 B 键<b>按住超过该阈值</b>开始持续吐球，松手即停。
     * 避免用户走路时不小心碰到 B 就出球。
     */
    public static long singleOpBLongPressMs = 500L;

    /**
     * 单人模式 LB / RB（瞄准 HIVE）触发阈值（毫秒）。
     *
     * <p>按住 LB / RB 超过该阈值后，车头锁定 HIVE 对应侧；松手恢复常规驾驶。
     */
    public static long singleOpHiveHoldMs = 300L;

    // ==================== 部件 ====================

    protected Chassis chassis;
    private Sweeper sweeper;
    protected Turret turret;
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
    /**
     * 上一帧 GP2 十字键各方向是否按住，用于识别按下边沿（自动瞄准时直接选择瞄准模式）。
     *
     * <p>每帧无条件刷新（含手动瞄准期间），避免从手动模式按住方向键步进转速后切回自动时，
     * 首帧被误判为一次新的按下而切换模式。
     */
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private boolean prevDpadUp = false;

    // ==================== 复位键运行时状态 ====================

    /** 复位键（P1 A）按住期间采集的有效视觉位姿；松开时取均值重设定位 */
    private final List<Pose2d> resetSamples = new ArrayList<>();
    /** 上一帧复位键是否按住，用于识别新一轮按住并清空样本 */
    private boolean prevResetHeld = false;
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

    // ==================== 单人模式运行时状态 ====================

    /** true = 单人模式（GP1 一人操控全部），false = 双人模式（默认） */
    private boolean singleOperatorMode = false;

    // 长按 / 按住 计时用：记录"按下瞬间"的 getRuntime() 秒数；未按下时为 -1

    /** 单人模式 B 吐球长按起始时间 (s)；-1 = 未按下 */
    private double singleOpBPressedAt = -1;
    /** 单人模式 B 是否已进入长按吐球态（到阈值后持续吐，直到松开） */
    private boolean singleOpBLongFiring = false;

    /** 单人模式 LB 瞄准 HIVE 左起始时间 (s)；-1 = 未按下 */
    private double singleOpLBPressedAt = -1;
    /** 单人模式 RB 瞄准 HIVE 右起始时间 (s)；-1 = 未按下 */
    private double singleOpRBPressedAt = -1;
    /** 单人模式 LB 是否已进入瞄准态 */
    private boolean singleOpLBHolding = false;
    /** 单人模式 RB 是否已进入瞄准态 */
    private boolean singleOpRBHolding = false;

    /** 单人模式切换边沿检测用 —— gamepad1.dpad_down 上一帧值 */
    private boolean prevSingleOpDpadDown = false;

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
     * 单人模式：HIVE 左侧或右侧瞄准点（仅取 x/y，heading 不参与底盘解算）。
     *
     * <p>HiveRectRed 在 y∈[-25,-1]，中线 y = -13；蓝方中心对称 y = 13。
     * HIVE 左右端点 x = ±24。
     *
     * @param leftSide true = HIVE 左侧 (x = -24)，false = HIVE 右侧 (x = +24)
     * @return 车头瞄准目标 Pose2d
     */
    protected Pose2d getHiveAimPose(boolean leftSide) {
        double x = leftSide ? -24.0 : 24.0;
        double y = (teamColor == TeamColor.RED) ? -13.0 : 13.0;
        return new Pose2d(new Vector2d(x, y), 0);
    }

    /**
     * 切换单人/双人模式时清空所有长按计时状态。
     *
     * <p>避免上一会话按下的 B / LB / RB 残留时间戳或锁定态被带入新会话。
     */
    private void clearSingleOpHoldStates() {
        singleOpBPressedAt = -1;
        singleOpBLongFiring = false;
        singleOpLBPressedAt = -1;
        singleOpLBHolding = false;
        singleOpRBPressedAt = -1;
        singleOpRBHolding = false;
        // 十字键边沿基准归零：双人用 GP2、单人用 GP1，切换瞬间若残留上一设备的按住态
        // 会吞掉新设备的第一帧边沿
        prevDpadUp = false;
        prevDpadLeft = false;
        prevDpadRight = false;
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
     * @return true = 保持当前融合定位不变（不调用 {@link RobotPosition#ResetPoseTo}）；
     *         false（默认）= 回退到本方 {@code ResetPoseRed/Blue} 起始位姿
     */
    protected boolean keepPoseWhenNoVisionOnReset() {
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
        turret = new Turret(hardwareMap, telemetry);
        turret.stop();

        telemetry.setMsTransmissionInterval(20);
        telemetry.addData("Team Color", teamColor == TeamColor.BLUE ? "BLUE" : "RED");
        telemetry.addData("Init Pose Source", storedPose != null ? "Stored robot state" : "Default StopPose");
        telemetry.addData("Init Pose", "%.2f, %.2f, %.1f deg",
                initPose.position.x, initPose.position.y, Math.toDegrees(initPose.heading.toDouble()));
        telemetry.addData("--- P1: 底盘 / 吃球 ---", "");
        telemetry.addData("Left Stick", "Chassis Drive");
        telemetry.addData("Right Stick X", "Chassis Rotation (disabled while aiming)");
        telemetry.addData("Left / Right Trigger", "Aim goal selected by LT / RT (hold)");
        telemetry.addData("X", "Toggle No-Head Mode");
        telemetry.addData("A", "Hold: freeze + sample vision; release: reset to mean pose (fallback ResetPose)");
        telemetry.addData("Left Bumper", "Sweeper Eat");
        telemetry.addData("Right Bumper", "Sweeper Output");
        telemetry.addData("P1: B", "Reset ball count");
        telemetry.addData("--- P2: 炮台 ---", "");
        telemetry.addData("B", "Toggle Auto / Manual Aim (auto by default)");
        telemetry.addData("Y", "Auto: toggle preload | Manual: hold to copy auto aim params");
        telemetry.addData("P2: LT / RT", "Manual goal: Down / Up (RED), Up / Down (BLUE)");
        telemetry.addData("Auto: A", "Fire + Brake (hold)");
        telemetry.addData("Auto: RB", "Force release BOTH triggers");
        telemetry.addData("Auto: Dpad L/R/Up", "Aim mode SMALL / BIG / BOTH");
        telemetry.addData("Goal half width", "%.1f in", HypParams.GoalHalfWidthIn);
        telemetry.addData("Manual: Sticks", "LstickY small pitch rate | RstickY big pitch rate | LstickX yaw rate");
        telemetry.addData("Manual: X", "Cycle yaw mode REL / ABS / GOAL");
        telemetry.addData("Manual: Dpad", "U/D big speed | L/R small speed");
        telemetry.addData("Manual: A", "Release BOTH triggers (hold; re-press after mode switch)");
        telemetry.addData("--- Single Operator (P1 Dpad-Down to toggle) ---", "");
        telemetry.addData("Single: Dpad U/L/R", "Aim mode BOTH / SMALL / BIG");
        telemetry.addData("Single: Y", "Auto: toggle preload");
        telemetry.addData("Single: B (hold)", "Output balls (>= %.0f ms)", singleOpBLongPressMs);
        telemetry.addData("Single: Start", "Reset ball count");
        telemetry.addData("Single: LT / RT", "Eat + aim goal / Fire + select goal (hold)");
        telemetry.addData("Single: LB / RB (hold)", "Chassis aim HIVE left / right (>= %.0f ms)", singleOpHiveHoldMs);
        telemetry.update();
        telemetry.setMsTransmissionInterval(250);

        waitForStart();

        // ==================== 启动门控：清除残留的 interrupt 标记 ====================
        // FTC SDK 11 的 LinearOpMode 把「OpModeThread 被 interrupt」当成两件事：
        //   isStarted()       = this.isStarted  || Thread.currentThread().isInterrupted()
        //   isStopRequested() = this.stopRequested || Thread.currentThread().isInterrupted()
        // （见 LinearOpMode#isStarted / #isStopRequested）。线程只要带着中断标记：
        //   waitForStart() 里的 runningNotifier.wait() 立刻抛 InterruptedException → 直接 return；
        //   紧接着 opModeIsActive() 立刻为 false；
        // → 主循环一帧都不执行就走到收尾段，runOpMode() 正常返回，SDK 再调 requestOpModeStop()。
        // 这正是「INIT 正常、按下开始键后立刻停止、Driver Station 没有任何异常文本」的唯一成因。
        // 真正的停止请求由 SDK 私有字段 stopRequested 表达（按 ■ / 换 OpMode 时置位，
        // internalStart() 会清 0），清中断标记不会掩盖它，因此这里显式清除。
        if (Thread.currentThread().isInterrupted()) {
            // 连 isStarted 都可能被这个标记污染，所以只能直接查 Thread 标记本身。
            // 此刻 SDK 的 stopRequested 仍是 false（internalStart() 刚清过），
            // 说明这不是真的停止请求，清除标记后主循环才能正常跑起来。
            Thread.interrupted();
            RobotLog.ww(TAG,
                    "启动时 OpModeThread 带有 interrupt 标记，已清除（否则会一帧不跑直接退出）");
            RobotLog.addGlobalWarningMessage(
                    "TeleOp start: OpModeThread was interrupted; flag cleared.");
        }

        // 子类可在此做一次启动校准（视觉均值 / 炮台零位），默认空
        onStartCalibration();

        int frameCount = 0;

        while (opModeIsActive()) {
            frameCount++;

            // ================ 共用部分（单人 / 双人都要） ====================

            // 单人模式切换：GP1 十字键↓边沿 → 翻转 singleOperatorMode
            // 从双人切到单人时：
            //   1) 清空所有长按计时状态，避免把旧按键残留带进新会话；
            //   2) 强制 autoAim=true——单人模式没有 GP2 B 切换键，默认手动会让整套
            //      自动瞄准 / 十字键 AIM 模式 / Y 预载 功能全部失效；
            //   3) 重置扳机武装（避免切换瞬间残留的 RT 按压直接开扳机）。
            if (gamepad1.dpad_down) {
                if (!prevSingleOpDpadDown) {
                    singleOperatorMode = !singleOperatorMode;
                    clearSingleOpHoldStates();
                    if (singleOperatorMode) {
                        autoAim = true;
                    }
                    fireArmed = false;
                }
            } else {
                prevSingleOpDpadDown = false;
            }
            // 重新判断边沿（上面已经翻转了 prevSingleOpDpadDown，这里补正）
            prevSingleOpDpadDown = gamepad1.dpad_down;

            // 每帧刷新定位（单人/双人都依赖 RobotPosition）
            RobotPosition.getInstance().update();

            // 单人/双人共用的 A 复位键（按住采集 + 松开均值复位）
            // 单人模式下 A 仍然是"重新定位"——和双人功能完全一致。
            boolean resetHeld = gamepad1.a;
            if (resetHeld) {
                if (!prevResetHeld) {
                    resetSamples.clear();   // 新一轮按住：丢弃上次残留
                }
                // 单人模式下按住 A 也会触发底盘 stop + 视觉采样，逻辑同双人
                chassis.stop(true);
                MT1Localizer mt1 = RobotPosition.getInstance().getFusionLocalizer().getMT1();
                if (mt1.isValid() && mt1.isHiveEstimated() && !mt1.isEkfUpdateRejected()) {
                    if (resetSamples.size() >= resetSampleLimit) {
                        resetSamples.remove(0);
                    }
                    resetSamples.add(mt1.getPose());
                }
            }
            prevResetHeld = resetHeld;

            if (gamepad1.aWasReleased()) {
                if (!resetSamples.isEmpty()) {
                    RobotPosition.getInstance().ResetPoseTo(computeMeanPose(resetSamples));
                } else if (!keepPoseWhenNoVisionOnReset()) {
                    Pose2d resetPose = (teamColor == TeamColor.BLUE)
                            ? HypParams.ResetPoseBlue : HypParams.ResetPoseRed;
                    RobotPosition.getInstance().ResetPoseTo(resetPose);
                }
                resetSamples.clear();
            }

            // Turret.FireReady 由单人/双人分支分别赋值，telemetry 共用
            Turret.FireReady ready = new Turret.FireReady(false, false);
            boolean assistHeld = false;   // 手动瞄准辅助复制（仅双人模式启用）

            // ============ 单人 / 双人 分支 ============
            if (!singleOperatorMode) {
                // ====================== 双人模式 ======================

                // ======== 球门选择：操作手手动指定（MT1 非 MIDDLE 读数优先级更高） ========
                // 放在 update() 之后：update() 会用本帧 MT1 的非 MIDDLE 观测覆盖手动选择；
                // 没有有效观测时保持上一帧读数或本次操作手输入。
                if (gamepad2.left_trigger > 0.5) {
                    // 红方 LT → AudienceDown；蓝方 LT → AudienceUp
                    RobotPosition.getInstance().setManualGoalDown(teamColor == TeamColor.RED);
                } else if (gamepad2.right_trigger > 0.5) {
                    // 红方 RT → AudienceUp；蓝方 RT → AudienceDown
                    RobotPosition.getInstance().setManualGoalDown(teamColor == TeamColor.BLUE);
                }

            // ======== P1：底盘 ========
            // 自动瞄准按住 A 时持续刹车：stop 只登记请求，硬件统一下发在 chassis.update() 内；
            // update 看到停止请求会下发零速并放下刹车。手动瞄准不受影响。
            if (autoAim && gamepad2.a) {
                chassis.stop(true);
            }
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
                    targetPitchBig = turret.shooterBig.getTargetPitch();
                    targetPitchSmall = turret.shooterSmall.getTargetPitch();
                    lastPitchTime = 0;
                }
            }
            // 自动瞄准时 GP2 十字键直接选择瞄准模式：左 → 小球，右 → 大球，上 → 共同（BOTH）
            if (autoAim) {
                if (gamepad2.dpad_left && !prevDpadLeft) {
                    turret.setAimMode(Turret.AimMode.SMALL);
                }
                if (gamepad2.dpad_right && !prevDpadRight) {
                    turret.setAimMode(Turret.AimMode.BIG);
                }
                if (gamepad2.dpad_up && !prevDpadUp) {
                    turret.setAimMode(Turret.AimMode.BOTH);
                }
            }
            // 边沿基准每帧刷新：手动瞄准期间方向键用于转速步进，不能让按住状态跨模式触发切换
            prevDpadLeft = gamepad2.dpad_left;
            prevDpadRight = gamepad2.dpad_right;
            prevDpadUp = gamepad2.dpad_up;
            // A 松开过一次才重新武装：启动时与每次切模式后都要求重按
            if (!gamepad2.a) {
                fireArmed = true;
            }
            boolean fireKey = gamepad2.a && fireArmed;

            if (autoAim && gamepad2.yWasReleased()) {
                preloadEnabled = !preloadEnabled;
            }
            if (gamepad2.xWasReleased()) {
                turret.cycleManualYawMode();
            }

            // 手动瞄准按住 Y：持续复制自动瞄准的发射参数（平转/俯仰/转速），松开后保持，
            // 直到操作手再次动摇杆或方向键（手动路径本身是"速率积分 + 步进"语义，不改动即保持）
            assistHeld = !autoAim && gamepad2.y;

            // 扳机键：自动瞄准用 RB 强制释放；手动瞄准用 A（已武装）同时释放两个扳机
            if (assistHeld) {
                ready = turret.updateAutoAssist();
                syncManualTargetsFromTurret();
            } else if (autoAim) {
                // 自动瞄准：A 按住即允许发射（同时刹车，见 P1 底盘段）；
                // RB 强制释放两个发射器（无视就绪与平转，也不受武装限制）
                boolean forceRelease = gamepad2.right_bumper;
                ready = turret.update(fireKey, preloadEnabled, forceRelease, forceRelease);
            } else {
                ready = updateManualTurret(fireKey);
            }

            // ======== 送球联动：扳机释放 → 强制供球，发射期间忽略一操 ========
            // 自动瞄准以 Turret 实际释放状态为准：它含 fireHoldTime 的最短保持窗口，
            // 否则就绪状态在档位边界逐帧抖动会让送球跟着断续，打断装填。
            // 手动瞄准的扳机就是已武装的 fireKey 本身。
            // 供球优先级最高；发射停止后恢复一操控制（RB 吐出 > LB 吃球 > 停转）。
            boolean firing = autoAim
                    ? (turret.isBigFiring() || turret.isSmallFiring())
                    : (!assistHeld && fireKey);
            if (firing) {
                sweeper.setGiveBall();
            } else if (gamepad1.right_bumper) {
                sweeper.setOutput();
            } else if (gamepad1.left_bumper) {
                sweeper.setEat();
            } else {
                sweeper.setStop();
            }

            // ======== 双人模式专属：B 键重置球计数 ========
            // 单人模式下 B 改作吐球，球计数重置放到单人分支末尾用 Start 键
            if (gamepad1.bWasPressed()) {
                RobotPosition.getInstance().resetBallCount();
            }

            // ============================================================
            // ====================== 单人模式 ======================
            // ============================================================
            } else {
                // ---- 球门选择：LT / RT 按住 ----
                if (gamepad1.left_trigger > 0.5) {
                    RobotPosition.getInstance().setManualGoalDown(teamColor == TeamColor.RED);
                } else if (gamepad1.right_trigger > 0.5) {
                    RobotPosition.getInstance().setManualGoalDown(teamColor == TeamColor.BLUE);
                }

                // ---- 瞄准模式切换：十字键 上=BOTH 左=SMALL 右=BIG（边沿触发）----
                // 用 prevDpad* 当边沿基准——这几个字段原是双人模式用的，共用过来避免每帧刷新
                if (gamepad1.dpad_up && !prevDpadUp) {
                    turret.setAimMode(Turret.AimMode.BOTH);
                }
                if (gamepad1.dpad_left && !prevDpadLeft) {
                    turret.setAimMode(Turret.AimMode.SMALL);
                }
                if (gamepad1.dpad_right && !prevDpadRight) {
                    turret.setAimMode(Turret.AimMode.BIG);
                }
                prevDpadUp = gamepad1.dpad_up;
                prevDpadLeft = gamepad1.dpad_left;
                prevDpadRight = gamepad1.dpad_right;

                // ---- 长按计时帧推进：B 吐球 / LB·RB 瞄准 HIVE ----
                double nowSec = getRuntime();

                // B 长按吐球
                if (gamepad1.b) {
                    if (singleOpBPressedAt < 0) singleOpBPressedAt = nowSec;
                    if (!singleOpBLongFiring
                            && (nowSec - singleOpBPressedAt) * 1000.0 >= singleOpBLongPressMs) {
                        singleOpBLongFiring = true;
                    }
                } else {
                    singleOpBPressedAt = -1;
                    singleOpBLongFiring = false;
                }

                // LB 瞄准 HIVE 左：按住到阈值后锁定，松开释放
                if (gamepad1.left_bumper) {
                    if (singleOpLBPressedAt < 0) singleOpLBPressedAt = nowSec;
                    singleOpLBHolding = ((nowSec - singleOpLBPressedAt) * 1000.0 >= singleOpHiveHoldMs);
                } else {
                    singleOpLBPressedAt = -1;
                    singleOpLBHolding = false;
                }
                // RB 瞄准 HIVE 右
                if (gamepad1.right_bumper) {
                    if (singleOpRBPressedAt < 0) singleOpRBPressedAt = nowSec;
                    singleOpRBHolding = ((nowSec - singleOpRBPressedAt) * 1000.0 >= singleOpHiveHoldMs);
                } else {
                    singleOpRBPressedAt = -1;
                    singleOpRBHolding = false;
                }

                // ---- 底盘控制 ----
                // 优先级（从高到低）：A 复位 stop → LB/RB 瞄准 HIVE → LT/RT 瞄准球门 → 常规驾驶
                // 注意：chassis.stop() 只登记停止请求，零速与刹车必须由本帧的 chassis.update() 下发，
                // 因此 A 分支同样要调用 update（零速），不能跳过。
                if (gamepad1.a) {
                    chassis.update(0, 0, 0);
                } else if (singleOpLBHolding) {
                    chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, getHiveAimPose(true));
                } else if (singleOpRBHolding) {
                    chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, getHiveAimPose(false));
                } else if (gamepad1.left_trigger > 0.5 && gamepad1.right_trigger <= 0.5) {
                    // LT 按住 → 底盘也同时瞄准球门（LT 既是吸球又是瞄准球门）
                    chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, aimGoal(true));
                } else if (gamepad1.right_trigger > 0.5 && gamepad1.left_trigger <= 0.5) {
                    chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, aimGoal(false));
                } else {
                    chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
                }

                // X：切换无头模式（边沿）
                if (gamepad1.xWasReleased()) {
                    chassis.exchangeUseNoHeadMode();
                }

                // ---- 炮台控制 ----
                // Y：自动瞄准下翻转预载开关（边沿）
                // 手动瞄准下 Y 暂不提供——如后续需要可考虑长按或其他空闲键
                if (gamepad1.yWasReleased() && autoAim) {
                    preloadEnabled = !preloadEnabled;
                }

                // 扳机武装：同双人模式——RT 松开过一次才允许发射
                if (gamepad1.right_trigger <= 0.5) {
                    fireArmed = true;
                }
                boolean fireKey = gamepad1.right_trigger > 0.5 && fireArmed;

                // 自动瞄准 / 手动瞄准共用同一套 Turret API
                // 注意：单人模式目前未暴露 auto/manual 切换键——
                // 默认 autoAim=true（自动瞄准），如需手动瞄准可考虑后续增加按键入口
                // 预载开关已由 Y 键直接控制（仅在 autoAim=true 时生效）
                if (autoAim) {
                    boolean forceRelease = false;   // 单人模式暂无强制释放键
                    ready = turret.update(fireKey, preloadEnabled, forceRelease, forceRelease);
                } else {
                    ready = updateManualTurret(fireKey);
                }

                // ---- 送球联动 + 吃球/吐球优先级 ----
                boolean firing = autoAim
                        ? (turret.isBigFiring() || turret.isSmallFiring())
                        : fireKey;
                if (firing) {
                    sweeper.setGiveBall();
                } else if (singleOpBLongFiring) {
                    // B 长按吐球——高优先级（仅次于发射送球）
                    sweeper.setOutput();
                } else if (gamepad1.left_trigger > 0.5 && gamepad1.right_trigger <= 0.5) {
                    // LT 按住吸球（且 RT 没按住发射）——次优先级
                    sweeper.setEat();
                } else {
                    sweeper.setStop();
                }

                // ---- 球计数重置：Start 键边沿 ----
                // 单人模式 B 改作吐球，用 Start 替代双人模式的 B 职责
                if (gamepad1.startWasPressed()) {
                    RobotPosition.getInstance().resetBallCount();
                }
            }   // ============ end if(!singleOperatorMode) / else ============

            // ======== 帧推进（共用）=======
            // ActionRunner.update() 自带一次 Dashboard 场地图发送；TeleOp 平时没有 Action，
            // 每帧调用会与下方 packet 重复发送（后发覆盖先发，位姿历史轨迹也画不出来）。
            // 因此只在确有 Action 待执行/执行中时才推进它。
            if (actionRunner.isBusy()) {
                actionRunner.update();
            }
            // 球道计数：光电门采样已在 RobotPosition.update() 内完成，
            // 满球停吸由 Sweeper 依据 getBallCount() 判定
            sweeper.update();

            // ======== Telemetry + packet（共用）=======
            telemetry.addData("Operator mode", singleOperatorMode ? "SINGLE (P1 only)" : "DUAL (P1+P2)");
            telemetry.addData("useNoHeadMode", chassis.getUseNoHeadMode());
            telemetry.addData("Aim mode", autoAim ? "AUTO" : "MANUAL");
            if (autoAim) {
                telemetry.addData("Preload", preloadEnabled ? "ON" : "OFF");
                telemetry.addData("Auto aim mode", turret.getAimMode());
                telemetry.addData("Auto aim mode effective", turret.getEffectiveAimMode());
            }
            // 车头与炮台共用的球门（单一来源，便于操作手确认"打的是哪一个门"）
            Pose2d sharedGoal = RobotPosition.getInstance().getGoalPose();
            telemetry.addData("Aim goal side", RobotPosition.getInstance().isGoalDown()
                    ? "AUDIENCE_DOWN" : "AUDIENCE_UP");
            telemetry.addData("Fire ready big", ready.big);
            telemetry.addData("Fire ready small", ready.small);
            
            telemetry.addData("Pose X", "%.2f in", RobotPosition.getInstance().getX());
            telemetry.addData("Pose Y", "%.2f in", RobotPosition.getInstance().getY());
            telemetry.addData("Pose Theta", "%.2f deg", Math.toDegrees(RobotPosition.getInstance().getTheta()));
            telemetry.addData("Reset vision samples", resetSamples.size());

            chassis.telemetry();
            sweeper.setTelemetry();
            turret.setTelemetry();

            if (!autoAim) {
                telemetry.addLine("--- manual targets ---");
                telemetry.addData("Manual assist (Y)", assistHeld ? "COPY AUTO" : "idle");
                telemetry.addData("Manual yaw mode", turret.getManualYawMode());
                telemetry.addData("Target speed big (tick/s)", targetSpeedBig);
                telemetry.addData("Target speed small (tick/s)", targetSpeedSmall);
                telemetry.addData("Target pitch big / small", "%.3f / %.3f", targetPitchBig, targetPitchSmall);
                telemetry.addData("Pitch rate (travel/s)", "%.2f", pitchRatePerSec);
                telemetry.addData("speedStep", speedStep);
            }
            telemetry.addData("Fire armed (A re-press)", fireArmed);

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
        turret.stop();

        // ==================== 退出诊断 ====================
        // 「一帧都没跑就停」是最难排查的一类故障（DS 上没有任何红字），这里把成因直接
        // 写到全局警告里：RobotLog.addGlobalWarningMessage 的内容会显示在 Driver Station 上，
        // 而且不受 OpMode 已经结束的影响。
        if (frameCount == 0) {
            String reason = isStopRequested()
                    ? (Thread.currentThread().isInterrupted() ? "thread interrupted" : "stop requested")
                    : "unknown";
            RobotLog.addGlobalWarningMessage(
                    "TeleOp ran 0 frames (%s, runtime=%.2fs)", reason, getRuntime());
        }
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
     * @return 本帧两个发射器是否具备发射条件
     */
    private Turret.FireReady updateManualTurret(boolean fireKey) {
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
        // 推右（axis = +1）→ 顺时针，对应负角速度；摇杆回中即停在当前角度
        double yawRate = -gamepad2.left_stick_x * Math.toRadians(maxYawRateDegPerSec);

        // ---- 十字键步进飞轮目标转速 ----
        int v = vertical.step(gamepad2.dpad_down, gamepad2.dpad_up, repeatPeriodMs);
        int h = horizontal.step(gamepad2.dpad_left, gamepad2.dpad_right, repeatPeriodMs);
        targetSpeedBig = clamp(targetSpeedBig + v * speedStep, 0, Shooter.BIG_PARAMS.flywheel.speedMax);
        targetSpeedSmall = clamp(targetSpeedSmall + h * speedStep, 0, Shooter.SMALL_PARAMS.flywheel.speedMax);

        // ---- 扳机：按住释放（A 同时释放大球与小球，需已武装）----
        return turret.updateManual(yawRate, pitchBig, pitchSmall,
                targetSpeedBig, targetSpeedSmall, fireKey, fireKey);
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
        if (!turret.isAutoAimReady()) {
            return;
        }
        targetPitchBig = turret.shooterBig.getTargetPitch();
        targetPitchSmall = turret.shooterSmall.getTargetPitch();
        targetSpeedBig = turret.shooterBig.getTargetSpeed();
        targetSpeedSmall = turret.shooterSmall.getTargetSpeed();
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
