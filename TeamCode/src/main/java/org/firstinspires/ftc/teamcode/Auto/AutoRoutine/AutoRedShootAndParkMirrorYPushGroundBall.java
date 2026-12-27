package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.PushGroundBall.PushGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.DeferredAction;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队 "推地球" 自动（JSON 起点）—— <b>开局原地发射 → 等 1 s → 第 1+2 段合并连续推球
 * → 第 2 段终点立即走第 3 段停靠</b>。
 *
 * <p>起点：{@link PushGroundBallPathJsonData#START_POSE}（RR (63.18, -13, 180°)）；
 * 路径来源：{@link PushGroundBallPathJsonData#buildPathRed()}
 * （Pedro pathShootAndPark-PushGroundBall.pp.json → Road Runner 场坐标）。
 *
 * <p>JSON 两段：line[0] 推球段（waitAfter=2.5s）+ line[1] 停靠段。
 * MirrorY 起点下路径几何会与正常起点版本不同（从当前位姿构建 Action），
 * 如需精确 MirrorY 版本请在 Pedro Pathing 里单独绘制并再导一次。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedShootAndPark-PushGroundBall", group = "AutoRoutine")
public class AutoRedShootAndParkMirrorYPushGroundBall extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    /** START 后多少毫秒触发发射（Dashboard 可调）。默认 5s。 */
    public static long SHOOT_DELAY_MS = 5000;
    /** 开局连续发射的发数（Dashboard 可调） */
    public static int START_SHOTS = 4;
    /** 发射结束后原地等待多少秒再出发走推球路线（Dashboard 可调） */
    public static double POST_SHOOT_DELAY_SEC = 1.0;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（红方） */
    private final TeamColor teamColor = TeamColor.RED;
    /** 红队起始位姿的 y 轴镜像 */
    private final Pose2d startPose = PushGroundBallPathJsonData.startPose();
    /** 红队 MirrorY 专用停靠位姿（备用参考，实际走 JSON 路径） */
    private final Pose2d stopPose = HypParams.StopPoseRedMirrorY;

    /**
     * 状态：IDLE 待机、SHOOTING 发射中、PUSH 第 1+2 段推球、PARKING 第 3 段停靠、STOP 结束
     */
    private enum State { IDLE, SHOOTING, PUSH, PARKING, STOP }
    private State state = State.IDLE;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作） */
    private boolean zoneEscapeActive = false;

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
        telemetry.addData("Start Pose (JSON)", startPose);
        telemetry.addData("Shoot Delay (ms)", SHOOT_DELAY_MS);
        telemetry.addData("Route", "shoot -> wait -> push(seg1+2) -> park(seg3)");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Auto Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        final boolean doShoot = AutoStartOptions.startShoot();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // ===== 盟友活动区守卫：闯入即中断当前动作并脱困 =====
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
                actionRunner.add(new GoToStopPose(teamColor, drive,
                        AutoParams.nearestSafePose(teamColor, guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, guardPose,
                                AutoParams.nearestSafePose(teamColor, guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (state) {
                    case IDLE:
                        // SHOOT_DELAY_MS 到点：按需发射，随后进入「等 1 s → 走第 1+2 段」流程
                        if (matchMs >= SHOOT_DELAY_MS) {
                            if (doShoot && shotsFired < START_SHOTS) {
                                actionRunner.add(FixedShootAction.opening(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.GROUND_START));
                                shotsFired = START_SHOTS;
                            }
                            state = State.SHOOTING;
                        }
                        break;

                    case SHOOTING:
                        // 发射结束 → 原地等 POST_SHOOT_DELAY_SEC 秒，随即跑第 1+2 段（合并成一条轨迹，
                        // 段间不停顿）；推球段不放铲、不开吸球，开跑 1 s 后抬铲（抬铲与行驶并行，不打断路径）
                        actionRunner.add(new ParallelAction(
                                new SequentialAction(
                                        new SleepAction(POST_SHOOT_DELAY_SEC),
                                        new DeferredAction(() -> PushGroundBallPathJsonData.buildPushTwoSegs(teamColor))),
                                new SequentialAction(
                                        new SleepAction(POST_SHOOT_DELAY_SEC + 1.0),
                                        new InstantAction(() -> sweeper.raiseShovelIfNotUp()))));
                        state = State.PUSH;
                        break;

                    case PUSH:
                        // 第 2 段终点到达后立即走第 3 段（停靠路线），中间不停顿
                        actionRunner.add(new DeferredAction(
                                () -> PushGroundBallPathJsonData.buildParkSeg(teamColor)));
                        parkScheduled = true;
                        state = State.PARKING;
                        break;

                    case PARKING:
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

            // 出发行驶后（推球段 + 停靠段）每帧把炮台拉回手动起始姿态
            if (state == State.PUSH || parkScheduled) {
                turretBig.updateManualStartPose();
                turretSmall.updateManualStartPose();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", state);
            telemetry.addData("Match(ms)", matchMs);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("Shots", shotsFired + "/" + START_SHOTS);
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
