package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * <b>手动递球发射</b> Action：与 {@link FixedShootAction} 同一骨架（底盘完全不动、炮台不做任何
 * 视觉/AprilTag 解算、yaw / 俯仰 / 飞轮转速全部按 {@link FixedShootAction.JsonPoint} 的 Dashboard
 * 常量直驱），唯一区别是<b>递球链路</b>照抄 TeleOp 手动阶段：
 * {@link Sweeper#setEat()} → {@link Sweeper#setOutput()} → 扣扳机 + {@link Sweeper#setGiveBallWithIntake()}。
 *
 * <p>时序：
 * <ol>
 *   <li><b>PRE_SPIN</b>：每帧 {@link Turret#update(double, double, int, boolean)}（扳机恒关）只预载飞轮；
 *       一旦飞轮达速（{@code turret.update} 返回就绪）或超过 {@link #preSpinTimeoutSec} 立刻进入下一阶段；</li>
 *   <li><b>FEED_EAT</b>：{@link Sweeper#setEat()}，持续 {@link #feedEatSec}；</li>
 *   <li><b>FEED_OUTPUT</b>：{@link Sweeper#setOutput()}，持续 {@link #feedOutputSec}；</li>
 *   <li><b>FEED_GIVE</b>：扣扳机 {@code turret.update(..., true)} + {@link Sweeper#setGiveBallWithIntake()}，
 *       持续 {@link #holdSec}；</li>
 *   <li><b>结束</b>：{@link Sweeper#setStop()}、停飞轮、{@link Turret#updateStow()}。</li>
 * </ol>
 *
 * <p>大球全程只预载、扳机保持 false（与 {@link FixedShootAction} / {@link AutoAimAction} 一致）。
 * 每个阶段每帧都调用 {@link Sweeper#update()}。
 */
@Disabled
@Config
public class ManualFeedShootAction implements Action {

    // ==================== 时序参数（Dashboard 可调） ====================

    /** 递球第 1 步：吸球 {@link Sweeper#setEat()} 持续时长 (s) */
    public static double feedEatSec = 0.6;
    /** 递球第 2 步：吐球 {@link Sweeper#setOutput()} 持续时长 (s) */
    public static double feedOutputSec = 0.3;
    /** 递球第 3 步：扣扳机 + {@link Sweeper#setGiveBallWithIntake()} 保持时长 (s) */
    public static double holdSec = 3.0;

    /** 预转最长等待时长 (s)：到点后强制开始递球（冷启动飞轮升速慢时的兜底） */
    public static double preSpinTimeoutSec = 3.0;
    /** 整体兜底超时 (s)：超时强制结束（停转收炮台） */
    public static double totalTimeoutSec = 20.0;
    /** 结束阶段是否停转并收炮台（{@code stop} + {@code updateStow}） */
    public static boolean stopAfterShoot = true;
    /** 调试开关：false 时只预转不扣扳机 */
    public static boolean allowFire = true;

    /** 最近一次发射动作的结束状态（Fired / Timeout），供 Dashboard 观察 */
    public static volatile String lastStatus = "";
    /** 最近一次发射动作实际完成的扳机次数 */
    public static volatile int lastShotsDone = 0;

    /** 本 Action 内部的发射时序阶段 */
    private enum Phase {
        /** 预转：飞轮升速、俯仰/平转到位，扳机关闭 */
        PRE_SPIN,
        /** 递球 1：吸球 */
        FEED_EAT,
        /** 递球 2：吐球 */
        FEED_OUTPUT,
        /** 递球 3：扣扳机 + 发射送球 */
        FEED_GIVE
    }

    private final MecanumDrive drive;
    private final Turret turretBig;
    private final Turret turretSmall;
    private final Sweeper sweeper;
    private final FixedShootAction.JsonPoint jsonPoint;
    private int selectedBigSpeed;
    private int selectedSmallSpeed;
    private double selectedPitchBig;
    private double selectedPitchSmall;
    private double selectedYawBig;
    private double selectedYawSmall;

    private ElapsedTime totalTimer;
    private ElapsedTime phaseTimer;
    private boolean initialized = false;
    private Phase phase = Phase.PRE_SPIN;
    private int shotsDone = 0;
    private boolean finished = false;

    /**
     * 开局发射（使用 {@link FixedShootAction} 的通用参数组）。
     */
    public static ManualFeedShootAction opening(MecanumDrive drive, Turret turretBig,
                                                Turret turretSmall, Sweeper sweeper) {
        return opening(drive, turretBig, turretSmall, sweeper, null);
    }

    /** JSON 族开局发射：使用 {@link FixedShootAction.JsonPoint} 指定发射点的独立参数。 */
    public static ManualFeedShootAction opening(MecanumDrive drive, Turret turretBig,
                                                Turret turretSmall, Sweeper sweeper,
                                                FixedShootAction.JsonPoint point) {
        return new ManualFeedShootAction(drive, turretBig, turretSmall, sweeper, point);
    }

    /**
     * @param drive       底盘（用于每帧下发 0 速度保持静止）
     * @param turretBig   大炮台（仅预载，不扣扳机）
     * @param turretSmall 小炮台（负责发射）
     * @param sweeper     集球器（递球三步）
     */
    public ManualFeedShootAction(MecanumDrive drive, Turret turretBig, Turret turretSmall,
                                 Sweeper sweeper) {
        this(drive, turretBig, turretSmall, sweeper, null);
    }

    /** JSON 族单次发射：使用 {@link FixedShootAction.JsonPoint} 指定发射点的独立参数。 */
    public ManualFeedShootAction(MecanumDrive drive, Turret turretBig, Turret turretSmall,
                                 Sweeper sweeper, FixedShootAction.JsonPoint point) {
        this.drive = drive;
        this.turretBig = turretBig;
        this.turretSmall = turretSmall;
        this.sweeper = sweeper;
        this.jsonPoint = point;
        selectParameters(point);
    }

    /**
     * 按发射点取参数：<b>直接读 {@link FixedShootAction} 的 Dashboard 字段</b>，
     * 不复制一套新的参数表——保证「参数与手动阶段一致」时只需改同一处。
     */
    private void selectParameters(FixedShootAction.JsonPoint point) {
        selectedBigSpeed = FixedShootAction.bigSpeed;
        selectedSmallSpeed = FixedShootAction.smallSpeed;
        selectedPitchBig = FixedShootAction.pitchBig;
        selectedPitchSmall = FixedShootAction.pitchSmall;
        selectedYawBig = FixedShootAction.yawBig;
        selectedYawSmall = FixedShootAction.yawSmall;
        if (point == null) {
            return;
        }
        switch (point) {
            case ROUTINE_START:
                selectedBigSpeed = FixedShootAction.jsonRoutineStartBigSpeed;
                selectedSmallSpeed = FixedShootAction.jsonRoutineStartSmallSpeed;
                selectedPitchBig = FixedShootAction.jsonRoutineStartPitchBig;
                selectedPitchSmall = FixedShootAction.jsonRoutineStartPitchSmall;
                selectedYawBig = FixedShootAction.jsonRoutineStartYawBig;
                selectedYawSmall = FixedShootAction.jsonRoutineStartYawSmall;
                break;
            case GROUND_START:
                selectedBigSpeed = FixedShootAction.jsonGroundStartBigSpeed;
                selectedSmallSpeed = FixedShootAction.jsonGroundStartSmallSpeed;
                selectedPitchBig = FixedShootAction.jsonGroundStartPitchBig;
                selectedPitchSmall = FixedShootAction.jsonGroundStartPitchSmall;
                selectedYawBig = FixedShootAction.jsonGroundStartYawBig;
                selectedYawSmall = FixedShootAction.jsonGroundStartYawSmall;
                break;
            case MIRROR_Y_START:
                selectedBigSpeed = FixedShootAction.jsonMirrorStartBigSpeed;
                selectedSmallSpeed = FixedShootAction.jsonMirrorStartSmallSpeed;
                selectedPitchBig = FixedShootAction.jsonMirrorStartPitchBig;
                selectedPitchSmall = FixedShootAction.jsonMirrorStartPitchSmall;
                selectedYawBig = FixedShootAction.jsonMirrorStartYawBig;
                selectedYawSmall = FixedShootAction.jsonMirrorStartYawSmall;
                break;
            case HIVE_DOWN_START:
                selectedBigSpeed = FixedShootAction.jsonHiveDownStartBigSpeed;
                selectedSmallSpeed = FixedShootAction.jsonHiveDownStartSmallSpeed;
                selectedPitchBig = FixedShootAction.jsonHiveDownStartPitchBig;
                selectedPitchSmall = FixedShootAction.jsonHiveDownStartPitchSmall;
                selectedYawBig = FixedShootAction.jsonHiveDownStartYawBig;
                selectedYawSmall = FixedShootAction.jsonHiveDownStartYawSmall;
                break;
            case SECOND_SHOOT:
                selectedBigSpeed = FixedShootAction.jsonSecondShootBigSpeed;
                selectedSmallSpeed = FixedShootAction.jsonSecondShootSmallSpeed;
                selectedPitchBig = FixedShootAction.jsonSecondShootPitchBig;
                selectedPitchSmall = FixedShootAction.jsonSecondShootPitchSmall;
                selectedYawBig = FixedShootAction.jsonSecondShootYawBig;
                selectedYawSmall = FixedShootAction.jsonSecondShootYawSmall;
                break;
            case FIRST_SHOOT:
                selectedBigSpeed = FixedShootAction.jsonFirstShootBigSpeed;
                selectedSmallSpeed = FixedShootAction.jsonFirstShootSmallSpeed;
                selectedPitchBig = FixedShootAction.jsonFirstShootPitchBig;
                selectedPitchSmall = FixedShootAction.jsonFirstShootPitchSmall;
                selectedYawBig = FixedShootAction.jsonFirstShootYawBig;
                selectedYawSmall = FixedShootAction.jsonFirstShootYawSmall;
                break;
            default:
                break;
        }
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (finished) {
            return false;
        }
        if (!initialized) {
            totalTimer = new ElapsedTime();
            phaseTimer = new ElapsedTime();
            phase = Phase.PRE_SPIN;
            phaseTimer.reset();
            initialized = true;
        }

        // 底盘全程保持静止
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));

        boolean triggerOn = allowFire && phase == Phase.FEED_GIVE;
        // 每帧按固定常量直驱：大球只预载（扳机恒 false），小球在递球第 3 步才扣扳机
        boolean bigReady = turretBig.update(selectedYawBig, selectedPitchBig, selectedBigSpeed, false);
        boolean smallReady = turretSmall.update(selectedYawSmall, selectedPitchSmall, selectedSmallSpeed, triggerOn);

        // 递球链路（与 TeleOp 手动阶段一致：吸球 → 吐球 → 发射送球），每阶段每帧都 update
        if (sweeper != null) {
            switch (phase) {
                case FEED_EAT:
                    sweeper.setEat();
                    break;
                case FEED_OUTPUT:
                    sweeper.setOutput();
                    break;
                case FEED_GIVE:
                    sweeper.setGiveBallWithIntake();
                    break;
                default:
                    sweeper.setStop();
                    break;
            }
            sweeper.update();
        }

        long phaseMs = (long) phaseTimer.milliseconds();
        switch (phase) {
            case PRE_SPIN:
                // 飞轮达速（或超过上限）立刻进入递球
                if ((bigReady && smallReady) || phaseMs >= (long) (preSpinTimeoutSec * 1000)) {
                    phase = Phase.FEED_EAT;
                    phaseTimer.reset();
                }
                break;

            case FEED_EAT:
                if (phaseMs >= (long) (feedEatSec * 1000)) {
                    phase = Phase.FEED_OUTPUT;
                    phaseTimer.reset();
                }
                break;

            case FEED_OUTPUT:
                if (phaseMs >= (long) (feedOutputSec * 1000)) {
                    phase = Phase.FEED_GIVE;
                    phaseTimer.reset();
                }
                break;

            case FEED_GIVE:
                if (phaseMs >= (long) (holdSec * 1000)) {
                    shotsDone++;
                    finish(packet, "Fired");
                    return false;
                }
                break;

            default:
                break;
        }

        long elapsedMs = (long) totalTimer.milliseconds();
        if (elapsedMs >= (long) (totalTimeoutSec * 1000)) {
            finish(packet, "Timeout");
            return false;
        }

        packet.put("ManualFeed point", jsonPoint == null ? "LEGACY" : jsonPoint.name());
        packet.put("ManualFeed phase", phase.name());
        packet.put("ManualFeed flywheel ready", bigReady && smallReady);
        packet.put("ManualFeed big ready", bigReady);
        packet.put("ManualFeed small ready", smallReady);
        packet.put("ManualFeed feed eat(s)", feedEatSec);
        packet.put("ManualFeed feed output(s)", feedOutputSec);
        packet.put("ManualFeed hold(s)", holdSec);
        packet.put("ManualFeed firing", triggerOn);
        packet.put("ManualFeed shots", shotsDone);
        packet.put("ManualFeed elapsed(ms)", elapsedMs);
        return true;
    }

    /** 结束：底盘停止、集球器停转；{@link #stopAfterShoot} 时停飞轮并收炮台 */
    private void finish(TelemetryPacket packet, String status) {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        if (sweeper != null) {
            sweeper.setStop();
            sweeper.update();
        }
        if (stopAfterShoot) {
            turretBig.stop();
            turretSmall.stop();
            turretBig.updateStow();
            turretSmall.updateStow();
        } else {
            // 只关扳机，飞轮保持在固定发射转速上待命
            turretSmall.update(selectedYawSmall, selectedPitchSmall, selectedSmallSpeed, false);
        }
        finished = true;
        lastStatus = status;
        lastShotsDone = shotsDone;

        packet.put("ManualFeed", status);
        packet.put("ManualFeed shots", shotsDone);
        packet.put("ManualFeed elapsed(ms)", (long) totalTimer.milliseconds());
    }
}
