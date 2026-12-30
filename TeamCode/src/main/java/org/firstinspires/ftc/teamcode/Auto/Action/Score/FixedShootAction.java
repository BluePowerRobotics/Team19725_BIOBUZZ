package org.firstinspires.ftc.teamcode.Auto.Action.Score;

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
import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.pathHiveDown;

/**
 * <b>固定参数发射</b> Action：底盘完全不动，炮台<b>不做任何视觉/AprilTag 解算</b>，
 * 平转角、俯仰、飞轮转速全部是 Dashboard 可调的
 * <b>常量</b>，发射原理与 TeleOp 手动发射一致（直接给定 yaw / 俯仰 / 转速 / 扳机，
 * 即 {@link Turret#update(double, double, int, boolean)}，与 {@code updateStow()} 同一条直驱通路）。
 *
 * <p>与 {@link AutoAimAction} 的区别：
 * <ul>
 *   <li>不再读取位姿、不再解算射程/仰角/转速，也不受 {@code RobotPosition} 是否可用影响；</li>
 *   <li>不再等待「瞄准到位」，只等待飞轮升速（{@link #preSpinSec} 最短延时 +
 *       {@link #preSpinTimeoutSec} 上限，与手动路径「操作手看转速起来再扣扳机」等价）；</li>
 *   <li>炮台全程保持固定角度，不会因为位姿噪声而转动。</li>
 * </ul>
 *
 * <p>时序（照抄 TeleOp 手动发射路径：扳机释放期间集球器
 * {@link Sweeper#setGiveBallWithIntake()} 送球，发射停止后 {@link Sweeper#setStop()}）：
 * <ol>
 *   <li><b>预转</b>：飞轮按固定转速、俯仰按固定角、扳机关闭；</li>
 *   <li><b>供球</b>：释放小球扳机（大球只预转、不发射，与原 {@code AutoAimAction} 一致）
 *       + 集球器送球，保持 {@link #burstHoldSec}（连发）或 {@link #singleShotHoldSec}（单发）；</li>
 *   <li><b>停止</b>：{@link Turret#stop()} + {@link Turret#updateStow()}（停转、关扳机、收炮台）。</li>
 * </ol>
 *
 * <p><b>所有常量实机需标定</b>：默认值取 TeleOp 手动发射的默认
 * （{@code targetPitchBig/Small = 0.5}、飞轮转速取该发射器预载上限 {@code Params.preSpeedMax}）。
 */
@Config
public class FixedShootAction implements Action {

    // ==================== 固定发射参数（Dashboard 可调，实机需标定） ====================

    /** 大球飞轮目标转速 (tick/s)，默认 = {@code Shooter.BIG_PARAMS.preSpeedMax}（1700），实机需标定 */
    public static int bigSpeed = 1600;
    /** 小球飞轮目标转速 (tick/s)，默认 = {@code Shooter.SMALL_PARAMS.preSpeedMax}（1850），实机需标定 */
    public static int smallSpeed = 1450;
    /** 大球俯仰舵机位置 [0,1]，默认取 TeleOp 手动发射的初值 {@code targetPitchBig = 0.5}，实机需标定 */
    public static double pitchBig = 0.3;
    /** 小球俯仰舵机位置 [0,1]，默认取 TeleOp 手动发射的初值 {@code targetPitchSmall = 0.5}，实机需标定 */
    public static double pitchSmall = 0.3;
    /** 大球炮台固定偏转角 (rad，车体相对，0 = 车头)，实机需标定 */
    public static double yawBig = 0.0;
    /** 小球炮台固定偏转角 (rad，车体相对，0 = 车头)，实机需标定 */
    public static double yawSmall = 0.0;

    /**
     * JSON 族的 6 个固定发射位置。红蓝共用参数：蓝方是红方绕场地中心旋转 180°，
     * 因此炮台相对车体的偏转角不变。
     */
    public enum JsonPoint {
        /** AutoRedRoutine / AutoBlueRoutinePath 的起点 */
        ROUTINE_START,
        /** RoutinePushGroundBall 与 ShootAndParkMirrorY-Take/PushGroundBall 共用的 (63.18,-13) 起点 */
        GROUND_START,
        /** AutoRed/BlueShootAndParkMirrorY 的 (-60.18,-10) 起点 */
        MIRROR_Y_START,
        /**
         * AutoRed/BlueShootAndParkMirrorY 的 HIVE 备用路线终点
         * （pathHiveDown 终点，到达后已原地转 180°）。
         */
        HIVE_DOWN_START,
        /** JSON SECOND_SHOOT_POSE */
        SECOND_SHOOT,
        /** JSON FIRST_SHOOT_POSE */
        FIRST_SHOOT
    }

    // JSON 族各发射点独立参数；默认沿用上面的通用值，实机按点分别标定。
    public static int jsonRoutineStartBigSpeed = 0, jsonRoutineStartSmallSpeed = 1337;
    public static double jsonRoutineStartPitchBig = 0.25, jsonRoutineStartPitchSmall = 0.24;
    public static double jsonRoutineStartYawBig = 0.0, jsonRoutineStartYawSmall = -0.2;

    public static int jsonGroundStartBigSpeed = 0, jsonGroundStartSmallSpeed = 1340;
    public static double jsonGroundStartPitchBig = 0.25, jsonGroundStartPitchSmall = 0.23;
    public static double jsonGroundStartYawBig = 0.0, jsonGroundStartYawSmall = -0.26;

    public static int jsonMirrorStartBigSpeed = 0, jsonMirrorStartSmallSpeed = 1345;
    public static double jsonMirrorStartPitchBig = 0.25, jsonMirrorStartPitchSmall = 0.13;
    public static double jsonMirrorStartYawBig = 0.0, jsonMirrorStartYawSmall = -0.26;

    // HIVE 备用路线终点：到达并原地转 180° 后发射。
    // 默认值先取与 MIRROR_Y_START 相同（未标定时不改变既有行为）；
    // 该点需实机单独标定——终点相对起点已掉头 180°，炮台相对车体的偏转角要重新测量。
    public static int jsonHiveDownStartBigSpeed = 0, jsonHiveDownStartSmallSpeed = 1344;
    public static double jsonHiveDownStartPitchBig = 0.25, jsonHiveDownStartPitchSmall = 0.18;
    public static double jsonHiveDownStartYawBig = 0.0, jsonHiveDownStartYawSmall = -0.26;

    public static int jsonSecondShootBigSpeed = 0, jsonSecondShootSmallSpeed = 1347;
    public static double jsonSecondShootPitchBig = 0.25, jsonSecondShootPitchSmall = 0.282;
    public static double jsonSecondShootYawBig = 0.0, jsonSecondShootYawSmall = -0.15;

    public static int jsonFirstShootBigSpeed = 0, jsonFirstShootSmallSpeed = 1345;
    public static double jsonFirstShootPitchBig = 0.25, jsonFirstShootPitchSmall = 0.22;
    public static double jsonFirstShootYawBig = 0.0, jsonFirstShootYawSmall = 0.15;

    // ==================== 时序参数（Dashboard 可调） ====================

    /** 预转最短等待时长 (s)：到点后即便未判定「飞轮到位」也开始供球 */
    public static double preSpinSec = 1.0;
    /** 预转最长等待时长 (s)：到点后强制开始供球（冷启动飞轮升速慢时的兜底） */
    public static double preSpinTimeoutSec = 3.0;

    /** 开局是否「一次扳机连发」（true = 连发；false = 多次单发），沿用原 AutoAimAction 语义 */
    public static boolean openingBurstMode = true;
    /** 连发模式：一次扳机保持（供球）时长 (s) */
    public static double burstHoldSec = 3.0;
    /** 单发模式：总发射次数 */
    public static int singleShotCount = 4;
    /** 单发模式：每次扳机保持（供球）时长 (s) */
    public static double singleShotHoldSec = 1.5;
    /** 单发模式：两次扳机之间的关闭时间 (s) */
    public static double singleShotGapSec = 0.35;

    /** 整体兜底超时 (s)：超时强制结束（停转收炮台） */
    public static double totalTimeoutSec = 20.0;
    /** 结束阶段是否停转并收炮台（{@code stop} + {@code updateStow}） */
    public static boolean stopAfterShoot = true;
    /** 调试开关：false 时只预转不供球 */
    public static boolean allowFire = true;

    /** 最近一次发射动作的结束状态（Fired / Timeout），供 Dashboard 观察 */
    public static volatile String lastStatus = "";
    /** 最近一次发射动作实际完成的扳机次数 */
    public static volatile int lastShotsDone = 0;

    /** 本 Action 内部的发射时序阶段 */
    private enum Phase {
        /** 预转：飞轮升速、俯仰/平转到位，扳机关闭 */
        PRE_SPIN,
        /** 供球：释放扳机 + 集球器送球 */
        GIVE,
        /** 单发模式两次发射之间的扳机关闭间隔 */
        GAP
    }

    private final MecanumDrive drive;
    private final Turret turretBig;
    private final Turret turretSmall;
    private final Sweeper sweeper;   // 可选集球器；非空时在供球期间自动送球
    /** true = 一次扳机连发（供球 {@link #burstHoldSec} 秒）；false = 多次单发 */
    private final boolean burst;
    private final int shotCount;
    private final double holdSec;
    private final JsonPoint jsonPoint;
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
     * 开局发射：按 {@link #openingBurstMode} 执行
     * （true = 一次扳机 {@link #burstHoldSec} 秒连发；
     * false = {@link #singleShotCount} 次单发，每次 {@link #singleShotHoldSec} 秒）。
     *
     * <p>一个 Action 即完成整组开局发射，调用方只需排队一次。
     */
    public static FixedShootAction opening(MecanumDrive drive, Turret turretBig,
                                          Turret turretSmall, Sweeper sweeper) {
        return opening(drive, turretBig, turretSmall, sweeper, null);
    }

    /** JSON 族开局发射：使用指定发射点独立的转速、俯仰和炮台偏转角。 */
    public static FixedShootAction opening(MecanumDrive drive, Turret turretBig,
                                          Turret turretSmall, Sweeper sweeper, JsonPoint point) {
        if (openingBurstMode) {
            return new FixedShootAction(drive, turretBig, turretSmall, sweeper,
                    true, burstHoldSec, 1, point);
        }
        return new FixedShootAction(drive, turretBig, turretSmall, sweeper,
                false, singleShotHoldSec, Math.max(1, singleShotCount), point);
    }

    /**
     * 单次发射（单发模式 1 次，扳机保持 {@link #singleShotHoldSec}）。
     * 用于循环中「每次到发射区打一发」等场景。
     *
     * @param drive       底盘（用于每帧下发 0 速度保持静止）
     * @param turretBig   大炮台（仅预转，不发射）
     * @param turretSmall 小炮台（负责发射）
     * @param sweeper     集球器；非空时本 Action 在供球期间 {@link Sweeper#setGiveBallWithIntake()} 送球
     */
    public FixedShootAction(MecanumDrive drive, Turret turretBig, Turret turretSmall, Sweeper sweeper) {
        this(drive, turretBig, turretSmall, sweeper, null);
    }

    /** JSON 族单次发射：使用指定发射点的独立参数。 */
    public FixedShootAction(MecanumDrive drive, Turret turretBig, Turret turretSmall,
                            Sweeper sweeper, JsonPoint point) {
        this(drive, turretBig, turretSmall, sweeper, false, singleShotHoldSec, 1, point);
    }

    private FixedShootAction(MecanumDrive drive, Turret turretBig, Turret turretSmall, Sweeper sweeper,
                             boolean burst, double holdSec, int shotCount, JsonPoint point) {
        this.drive = drive;
        this.turretBig = turretBig;
        this.turretSmall = turretSmall;
        this.sweeper = sweeper;
        this.burst = burst;
        this.holdSec = Math.max(0.05, holdSec);
        this.shotCount = burst ? 1 : Math.max(1, shotCount);
        this.jsonPoint = point;
        selectParameters(point);
    }

    private void selectParameters(JsonPoint point) {
        selectedBigSpeed = bigSpeed;
        selectedSmallSpeed = smallSpeed;
        selectedPitchBig = pitchBig;
        selectedPitchSmall = pitchSmall;
        selectedYawBig = yawBig;
        selectedYawSmall = yawSmall;
        if (point == null) {
            return;
        }
        switch (point) {
            case ROUTINE_START:
                selectedBigSpeed = jsonRoutineStartBigSpeed;
                selectedSmallSpeed = jsonRoutineStartSmallSpeed;
                selectedPitchBig = jsonRoutineStartPitchBig;
                selectedPitchSmall = jsonRoutineStartPitchSmall;
                selectedYawBig = jsonRoutineStartYawBig;
                selectedYawSmall = jsonRoutineStartYawSmall;
                break;
            case GROUND_START:
                selectedBigSpeed = jsonGroundStartBigSpeed;
                selectedSmallSpeed = jsonGroundStartSmallSpeed;
                selectedPitchBig = jsonGroundStartPitchBig;
                selectedPitchSmall = jsonGroundStartPitchSmall;
                selectedYawBig = jsonGroundStartYawBig;
                selectedYawSmall = jsonGroundStartYawSmall;
                break;
            case MIRROR_Y_START:
                selectedBigSpeed = jsonMirrorStartBigSpeed;
                selectedSmallSpeed = jsonMirrorStartSmallSpeed;
                selectedPitchBig = jsonMirrorStartPitchBig;
                selectedPitchSmall = jsonMirrorStartPitchSmall;
                selectedYawBig = jsonMirrorStartYawBig;
                selectedYawSmall = jsonMirrorStartYawSmall;
                break;
            case HIVE_DOWN_START:
                selectedBigSpeed = jsonHiveDownStartBigSpeed;
                selectedSmallSpeed = jsonHiveDownStartSmallSpeed;
                selectedPitchBig = jsonHiveDownStartPitchBig;
                selectedPitchSmall = jsonHiveDownStartPitchSmall;
                selectedYawBig = jsonHiveDownStartYawBig;
                selectedYawSmall = jsonHiveDownStartYawSmall;
                break;
            case SECOND_SHOOT:
                selectedBigSpeed = jsonSecondShootBigSpeed;
                selectedSmallSpeed = jsonSecondShootSmallSpeed;
                selectedPitchBig = jsonSecondShootPitchBig;
                selectedPitchSmall = jsonSecondShootPitchSmall;
                selectedYawBig = jsonSecondShootYawBig;
                selectedYawSmall = jsonSecondShootYawSmall;
                break;
            case FIRST_SHOOT:
                selectedBigSpeed = jsonFirstShootBigSpeed;
                selectedSmallSpeed = jsonFirstShootSmallSpeed;
                selectedPitchBig = jsonFirstShootPitchBig;
                selectedPitchSmall = jsonFirstShootPitchSmall;
                selectedYawBig = jsonFirstShootYawBig;
                selectedYawSmall = jsonFirstShootYawSmall;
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

        // 底盘全程保持静止：只由炮台按固定参数发射
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));

        boolean triggerOn = allowFire && phase == Phase.GIVE;
        // 每帧按固定常量直驱：平转 / 俯仰 / 飞轮转速 / 扳机（与手动直驱同一接口）
        boolean bigReady = turretBig.update(selectedYawBig, selectedPitchBig, selectedBigSpeed, false);
        boolean smallReady = turretSmall.update(selectedYawSmall, selectedPitchSmall, selectedSmallSpeed, triggerOn);

        if (sweeper != null) {
            if (triggerOn) {
                sweeper.setGiveBallWithIntake();   // 与 TeleOp 手动发射一致：发射期间强制送球
            } else {
                sweeper.setStop();
            }
            sweeper.update();
        }

        long phaseMs = (long) phaseTimer.milliseconds();
        switch (phase) {
            case PRE_SPIN:
                // 最短延时到 + 飞轮/俯仰到位（或超过上限）才供球
                if (phaseMs >= (long) (preSpinSec * 1000)
                        && ((bigReady && smallReady) || phaseMs >= (long) (preSpinTimeoutSec * 1000))) {
                    phase = Phase.GIVE;
                    phaseTimer.reset();
                }
                break;

            case GIVE:
                if (phaseMs >= (long) (holdSec * 1000)) {
                    shotsDone++;
                    if (burst || shotsDone >= shotCount) {
                        finish(packet, "Fired");
                        return false;
                    }
                    phase = Phase.GAP;   // 单发模式：先关扳机，间隔后再预转
                    phaseTimer.reset();
                }
                break;

            case GAP:
                if (phaseMs >= (long) (singleShotGapSec * 1000)) {
                    phase = Phase.PRE_SPIN;
                    phaseTimer.reset();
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

        packet.put("FixedShoot point", jsonPoint == null ? "LEGACY" : jsonPoint.name());
        packet.put("FixedShoot phase", phase.name());
        packet.put("FixedShoot hold(s)", holdSec);
        packet.put("FixedShoot shots", shotsDone + "/" + shotCount);
        packet.put("FixedShoot big ready", bigReady);
        packet.put("FixedShoot small ready", smallReady);
        packet.put("FixedShoot firing", triggerOn);
        packet.put("FixedShoot elapsed(ms)", elapsedMs);
        return true;
    }

    /** 结束：底盘停止、集球器停转；{@link #stopAfterShoot} 时停转并收炮台 */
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

        packet.put("FixedShoot", status);
        packet.put("FixedShoot shots", shotsDone + "/" + shotCount);
        packet.put("FixedShoot elapsed(ms)", (long) totalTimer.milliseconds());
    }
}
