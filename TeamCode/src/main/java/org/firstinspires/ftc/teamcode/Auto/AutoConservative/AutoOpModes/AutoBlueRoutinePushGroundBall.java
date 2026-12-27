package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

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

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.PushGroundBall.Routine_PushGroundBall_PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.AllyZoneHoldAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.FixedShootAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.DeferredAction;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 蓝队自动阶段 —— 推球版规定路线（PushGroundBall，红方路径中心对称）。
 *
 * <p>路线同红方，路径数据由 {@link Routine_PushGroundBall_PathJsonData}
 * 的 {@code *Blue} 系列方法提供（RR 坐标原点中心对称）。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueRoutine-PushGroundBall-C", group = "AutoConservative")
public class AutoBlueRoutinePushGroundBall extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = true;

    private enum RoutineState {
        START_SHOOT, PATH_TO_SHOOT_2, AIM_SHOOT_2,
        PATH_TO_SHOOT_1, AIM_SHOOT_1, PATH_BACK,
        PATH_CONTINUE, PARKING, STOP
    }

    public static int START_SHOTS = 4;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    private final TeamColor teamColor = TeamColor.BLUE;
    /** 蓝方起点 = 红方起点的中心对称 (x,y)→(-x,-y), heading→+π */
    private final Pose2d startPose = Routine_PushGroundBall_PathJsonData.startPoseBlue();

    private RoutineState currentState = RoutineState.START_SHOOT;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否已做过一次 HIVE 换侧（只换一次，避免来回换） */
    private boolean hiveSwapped = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Routine_PushGroundBall_PathJsonData.WAIT_AT_SEGMENT_END = false;

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized (PushGroundBall, BLUE)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose", "(" + startPose.position.x + "," + startPose.position.y
                + ") heading=" + Math.toDegrees(startPose.heading.toDouble()) + "°");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        final boolean startShoot = AutoStartOptions.startShoot();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != RoutineState.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking();
            }

            if (!actionRunner.isBusy()) {
                // 发射前 HIVE 抬升侧判定（每帧取值；换侧只做一次，避免来回换）
                boolean hiveLifted = HiveSideSwap.isHiveLifted();
                switch (currentState) {
                    case START_SHOOT:
                        if (startShoot && shotsFired < START_SHOTS && !hiveLifted && !hiveSwapped) {
                            // 发射前确认是否位于 HIVE 抬升侧；不在抬升侧 → 沿 pathHiveDown 去另一个发射点后重试
                            hiveSwapped = true;
                            actionRunner.add(HiveSideSwap.buildSwapAction(teamColor, drive,
                                    RobotPosition.getInstance().getPose2d()));
                            break;
                        }
                        if (startShoot && shotsFired < START_SHOTS) {
                            actionRunner.add(FixedShootAction.opening(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.GROUND_START));
                            shotsFired = START_SHOTS;
                        }
                        currentState = RoutineState.PATH_TO_SHOOT_2;
                        break;

                    case PATH_TO_SHOOT_2:
                        // 推球段：不放铲、不开吸球；段末直接进入「去线 + Pen Stroke」前往第二发射点，
                        // 该段开跑 1 s 后再抬铲（抬铲与行驶并行，不打断路径）
                        actionRunner.add(new SequentialAction(
                                new DeferredAction(() -> Routine_PushGroundBall_PathJsonData.buildPushSegOnly(teamColor)),
                                new ParallelAction(
                                        new DeferredAction(() -> Routine_PushGroundBall_PathJsonData.buildAfterPushToSecondShoot(teamColor)),
                                        new SequentialAction(new SleepAction(1.0),
                                                new InstantAction(() -> sweeper.raiseShovelIfNotUp())))));
                        currentState = RoutineState.AIM_SHOOT_2;
                        break;

                    case AIM_SHOOT_2: {
                        MT1Localizer.HiveState hs = RobotPosition.getInstance().getHiveState();
                        boolean liftedSide = hs == MT1Localizer.HiveState.AUDIENCE_UP
                                || hs == MT1Localizer.HiveState.AUDIENCE_DOWN;
                        if (liftedSide) {
                            actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.SECOND_SHOOT));
                            currentState = RoutineState.PATH_CONTINUE;
                        } else {
                            currentState = RoutineState.PATH_TO_SHOOT_1;
                        }
                        break;
                    }

                    case PATH_TO_SHOOT_1:
                        sweeper.raiseShovelIfNotUp();  // 前往发射点途中抬铲（已抬起则不改变）
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                Routine_PushGroundBall_PathJsonData.buildPath3ToFirstShootBlue(),
                                () -> Routine_PushGroundBall_PathJsonData.buildPath3ToFirstShootBlue(), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.AIM_SHOOT_1;
                        break;

                    case AIM_SHOOT_1:
                        actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.FIRST_SHOOT));
                        currentState = RoutineState.PATH_BACK;
                        break;

                    case PATH_BACK:
                        sweeper.raiseShovelIfNotUp();  // 前往发射点途中抬铲（已抬起则不改变）
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                Routine_PushGroundBall_PathJsonData.buildPath3BackToSecondShootBlue(),
                                () -> Routine_PushGroundBall_PathJsonData.buildPath3BackToSecondShootBlue(), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.PATH_CONTINUE;
                        break;

                    case PATH_CONTINUE:
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                Routine_PushGroundBall_PathJsonData.buildPathContinueBlue(),
                                () -> Routine_PushGroundBall_PathJsonData.buildPathContinueBlue(), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.PARKING;
                        break;

                    case PARKING:
                        if (!parkScheduled) {
                            startParking();
                        } else {
                            currentState = RoutineState.STOP;
                        }
                        break;

                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            if (parkScheduled) {
                turretBig.updateManualStartPose();
                turretSmall.updateManualStartPose();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", currentState);
            telemetry.addData("Start Shoot", startShoot);
            telemetry.addData("Shots fired", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("HiveState", RobotPosition.getInstance().getHiveState());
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

    private void startParking() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(Routine_PushGroundBall_PathJsonData.buildPathParkingSmart(TeamColor.BLUE));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
