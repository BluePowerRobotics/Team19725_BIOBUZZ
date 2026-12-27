package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ManualFeedShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY.HiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY.ParkAfterHiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY.ShootAndParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ParkOnly.ParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.FusionLocalizer.AdaptiveEKFLocalizer;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.DeferredAction;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队极简自动 —— <b>HIVE 抬升侧检测 → 原地发射 / 备用路线发射 + 待机 + 最后 3.5s 停靠</b>（y 轴镜像起点）。
 *
 * <p>与 {@link AutoRedShootAndPark} 行为完全一致，唯一区别是起始位姿为
 * {@link HypParams#startPoseRedMirrorY}（(41.3, -55, π)，原起点 x 取反）。
 *
 * <p><b>发射机制</b>（与 {@link AutoRedShootAndParkMirrorYManualFeed} 完全一致）：使用
 * {@link ManualFeedShootAction}，递球链路与 TeleOp 手动阶段一致（吸球 → 吐球 → 扣扳机 + 发射送球）；
 * 一旦 HIVE 的 Apriltag 解算成功（{@code hiveEstimated}）就立刻投递发射动作预载飞轮，
 * 达速后立刻扣扳机，不再按固定延时触发。
 *
 * <p><b>HIVE 抬升侧分支</b>：START 后 7 s 内确认机器处于 HIVE 抬升侧
 * （MT1 解算成功且状态非 MIDDLE / UNKNOWN）→ 不移动，按原逻辑原地发射；
 * 超时未确认 → 先跑 {@link HiveDownPathJsonData}（直线下到 HIVE 下方 + 原地转 180°），
 * 再用固定参数 {@code HIVE_DOWN_START} 发射，发射结束后走 {@link ParkAfterHiveDownPathJsonData}
 * 专用停车路线（不再用 {@link ShootAndParkMirrorYPathJsonData}）。
 */
@Config
@Autonomous(name = "AutoRedShootAndParkMirrorY-C", group = "AutoConservative")
public class AutoRedShootAndParkMirrorY extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    /** 保留的 Dashboard 参数：本版触发条件改为「检测到 HIVE 标签即刻发射」，默认 0（不再参与判定）。 */
    public static long SHOOT_DELAY_MS = 0;
    /** 开局连续发射的发数（Dashboard 可调） */
    public static int START_SHOTS = 4;
    /** 开局 HIVE 抬升侧检测超时 (ms)：超时仍未确认 → 走 HiveDown 备用路线（Dashboard 可调） */
    public static long HIVE_TAG_TIMEOUT_MS = 7000;
    /** hiveDown 分支发射结束后的原地纯等待时长 (s)：Dashboard 可调 */
    public static double HIVE_DOWN_WAIT_SEC = 3.0;
    /**
     * 是否启用 HiveDown + ParkAfterHiveDown 备用路线（Dashboard 可调）。
     *
     * <p>false（默认）：7 s 未检测到 HIVE 抬升侧也**不移动**，按 normal 逻辑原地发射，
     * 最后 3.5 s 仍走普通停车路径。<br>
     * true：7 s 未检测到 HIVE 抬升侧 → 走 pathHiveDown → 发射 → 等待
     * {@link #HIVE_DOWN_WAIT_SEC} → 走 pathParkAfterHiveDown 停车。
     */
    public static boolean ENABLE_HIVE_DOWN_ROUTE = false;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（红方） */
    private final TeamColor teamColor = TeamColor.RED;
    /** 红队起始位姿的 y 轴镜像：(41.3, -55, π) */
    private final Pose2d startPose = ShootAndParkMirrorYPathJsonData.startPose();
    /** 红队 MirrorY 专用停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseRedMirrorY;

    /**
     * 状态：HIVE_WAIT 开局检测抬升侧、IDLE 待机、HIVE_DOWN 备用路线行驶中、
     * SHOOTING 发射中、PARK_WAIT 第一段已跑完、在停靠点等待最后 3.5 s、
     * PARK_BY_HIVE_DOWN 备用分支专用停车路线行驶中、
     * PARKING 停靠、STOP 结束
     */
    private enum State { HIVE_WAIT, IDLE, HIVE_DOWN, SHOOTING, PARK_WAIT, PARK_BY_HIVE_DOWN, PARKING, STOP }
    private State state = State.HIVE_WAIT;
    /** 本局实际走的路线（遥测）：undecided 未判定 / normal 原地发射 / hiveDown 跨场备用路线 */
    private String routeLabel = "undecided";
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作） */
    private boolean zoneEscapeActive = false;

    /**
     * 投递「HIVE 下方发射后」的专用停车路线（{@code pathParkAfterHiveDown}，2 段、不含掉头）。
     *
     * <p>同时把 {@code parkScheduled} 置位：末段「剩 3 s 调度停靠」看到该标志后不会再 clear 队列、
     * 也不会再用 {@link ShootAndParkMirrorYPathJsonData} 的普通停车路径覆盖本路线。
     */
    private void scheduleParkAfterHiveDown() {
        ParkAfterHiveDownPathJsonData.WAIT_AT_SEGMENT_END = false;
        // 发射结束后先原地纯等待 HIVE_DOWN_WAIT_SEC 秒，再走专用停车路线
        actionRunner.add(new SequentialAction(
                new SleepAction(HIVE_DOWN_WAIT_SEC),
                new DeferredAction(() -> ParkAfterHiveDownPathJsonData.buildPath(teamColor))));
        parkScheduled = true;
        routeLabel = "hiveDown+wait+parkAfterHiveDown";
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose (MirrorY)", startPose);
        telemetry.addData("Shoot Delay (ms)", SHOOT_DELAY_MS);
        telemetry.addData("Route", "hive tag -> shoot(manual feed) -> idle -> park");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Auto Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        // MirrorY 组不做开局视觉复位：直接用融合定位（Limelight + Pinpoint + EKF）做全场定位
        // （起点位姿由 Chassis 构造时注入，之后由 RobotPosition.update() 每帧推进）。
        final boolean doShoot = AutoStartOptions.startShoot();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // 剩 3s → 调度停靠
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                if (routeLabel.startsWith("hiveDown")) {
                    // 本局已走 hiveDown 备用分支：停车路线由 PARK_BY_HIVE_DOWN 统一投递
                    parkScheduled = true;
                } else if (state == State.PARK_WAIT) {
                    // 第一段已跑完并在停靠点等待 → 只补走 pathParkMirrorY 末段（约 8 in）
                    actionRunner.add(ParkMirrorYPathJsonData.buildLastSegRed());
                    parkScheduled = true;
                    state = State.PARKING;
                } else {
                    // 第一段还没跑完（时间不够）→ 兜底：直接走完整停靠路径
                    actionRunner.clear();
                    ParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = false;
                    actionRunner.add(ParkMirrorYPathJsonData.buildPathRedMirrorY());
                    parkScheduled = true;
                    state = State.PARKING;
                }
            }

            // ===== 开局 HIVE 抬升侧检测（7 s 内确认 → 原地发射；超时 → 跨场备用路线）=====
            // 判据：MT1 解算成功（isHiveEstimated）且状态既不是 MIDDLE 也不是 UNKNOWN，
            //      即 HIVE 稳定偏向 AUDIENCE_UP / AUDIENCE_DOWN 一侧 → 机器处于 HIVE 抬升侧。
            // MT1 复用融合定位器内部的实例：本轮 RobotPosition.update() 已推进 EKF 并刷新 MT1，
            // 这里直接读本帧结果，不要再调 mt1.update()；融合定位不可用（fusion 为 null）时
            // 一律判为「未检测到」，交给 7 s 超时兜底，绝不因空指针中断整局。
            AdaptiveEKFLocalizer fusion = RobotPosition.getInstance().getFusionLocalizer();
            MT1Localizer mt1 = (fusion == null) ? null : fusion.getMT1();
            boolean hiveEstimated = false;
            MT1Localizer.HiveState hiveState = MT1Localizer.HiveState.UNKNOWN;
            double hiveAngleRad = Double.NaN;
            if (mt1 != null) {
                hiveEstimated = mt1.isHiveEstimated();
                hiveState = mt1.getHiveState();
                hiveAngleRad = mt1.getHiveAngle();
            }
            boolean hiveLifted = hiveEstimated
                    && hiveState != MT1Localizer.HiveState.MIDDLE
                    && hiveState != MT1Localizer.HiveState.UNKNOWN;
            long hiveDetectRemainMs = Math.max(0L, HIVE_TAG_TIMEOUT_MS - matchMs);

            if (state == State.HIVE_WAIT) {
                if (hiveLifted) {
                    // 抬升侧已确认：不做任何额外移动，按原逻辑原地发射
                    routeLabel = "normal";
                    state = State.IDLE;
                } else if (matchMs >= HIVE_TAG_TIMEOUT_MS) {
                    if (!ENABLE_HIVE_DOWN_ROUTE) {
                        // 关闭备用路线：不移动，按 normal 逻辑原地发射
                        routeLabel = "normal(no hiveDown)";
                        state = State.IDLE;
                    } else {
                        // 超时仍未确认：先直线下到 HIVE 下方（不含掉头），之后再发射
                        routeLabel = "hiveDown";
                        HiveDownPathJsonData.WAIT_AT_SEGMENT_END = false;
                        actionRunner.add(HiveDownPathJsonData.buildPath(teamColor));
                        state = State.HIVE_DOWN;
                    }
                }
            }

            // ===== 盟友活动区（我方禁止活动区）守卫：闯入即中断当前动作并脱困 =====
            Pose2d guardPose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = !ENABLE_ALLY_ZONE_GUARD || parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, guardPose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, guardPose, AutoParams.nearestSafePose(teamColor, guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (state) {
                    case HIVE_WAIT:
                        // 检测阶段只做判定，不投递任何移动
                        break;

                    case IDLE:
                        // 检测到 HIVE 标签即刻投递（立刻预载飞轮，达速即扣扳机发射），不再等 SHOOT_DELAY_MS
                        if (doShoot && shotsFired < START_SHOTS && hiveEstimated) {
                            actionRunner.add(ManualFeedShootAction.opening(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.MIRROR_Y_START));
                            shotsFired = START_SHOTS;
                            state = State.SHOOTING;
                        }
                        break;

                    case HIVE_DOWN:
                        // 备用路线（含终点原地转 180°）已执行完 → 用该点的固定参数发射
                        if (doShoot) {
                            actionRunner.add(ManualFeedShootAction.opening(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.HIVE_DOWN_START));
                            shotsFired = START_SHOTS;   // 与开局发射共用发数上限，避免 IDLE 再补射
                            state = State.SHOOTING;
                        } else {
                            // 不发射：直接走备用分支的专用停车路线
                            scheduleParkAfterHiveDown();
                            state = State.PARK_BY_HIVE_DOWN;
                        }
                        break;

                    case SHOOTING:
                        // 备用分支：接专用停车路线；普通分支：立即走 pathShootAndParkMirrorY
                        // 唯一段到停靠点，然后原地等待最后 3.5 s
                        if (routeLabel.startsWith("hiveDown")) {
                            scheduleParkAfterHiveDown();
                            state = State.PARK_BY_HIVE_DOWN;
                        } else {
                            // 只走 pathParkMirrorY 的第 1 段（停在停靠格外），最后 3.5 s 再走末段进位
                            ParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = false;
                            actionRunner.add(ParkMirrorYPathJsonData.buildSeg1Red());
                            state = State.PARK_WAIT;
                        }
                        break;

                    case PARK_WAIT:
                        // 第一段行驶中 / 已到停靠点：只等最后 3.5 s，不投递任何动作
                        break;

                    case PARK_BY_HIVE_DOWN:
                        // pathParkAfterHiveDown 跑完：炮台收纳后结束（不再走普通停车路线）
                        turretBig.updateManualStartPose();
                        turretSmall.updateManualStartPose();
                        state = State.STOP;
                        break;

                    case PARKING:
                        // 停靠阶段炮台复位到手动起始姿态：yaw 朝车头 (0 rad)、俯仰 0.5、飞轮停、扳机关
                        turretBig.updateManualStartPose();
                        turretSmall.updateManualStartPose();
                        state = State.STOP;
                        break;

                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            // 停靠阶段炮台复位：停靠一旦调度，每帧都把炮台拉回手动起始姿态。
            // 只在 PARKING 状态里下发一帧是无效的——停靠行驶全程炮台会保持瞄准位姿，
            // 而最后一帧的回正又会立刻被收尾的 turretBig/turretSmall.stop() / 循环退出吞掉
            // （yaw 是位置闭环，功率一归零就停在原处，只有舵机俯仰会被保持）。
            if (parkScheduled) {
                turretBig.updateManualStartPose();
                turretSmall.updateManualStartPose();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", state);
            telemetry.addData("Match(ms)", matchMs);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Shots", shotsFired + "/" + START_SHOTS);
            // HIVE 检测判据的真实取值（estimated / state / angle），便于实机确认
            telemetry.addData("HiveDetect(ms)", hiveDetectRemainMs);
            telemetry.addData("Hive estimated", hiveEstimated);
            telemetry.addData("Hive state", hiveState);
            telemetry.addData("Hive angle(deg)", Math.toDegrees(hiveAngleRad));
            telemetry.addData("Route", routeLabel);
            telemetry.addData("HiveTag", mt1 == null ? "no fusion" : "ready");
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();
        chassis.stop();
        chassis.update(0, 0, 0);
    }
}
