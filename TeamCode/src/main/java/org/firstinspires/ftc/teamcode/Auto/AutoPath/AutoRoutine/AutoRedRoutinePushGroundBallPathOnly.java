package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.PushGroundBall.Routine_PushGroundBall_PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队 PushGroundBall —— PathOnly（仅底盘路径规划，无 Turret/Sweeper/发射动作）。
 *
 * <p>路径与分支逻辑与 {@code AutoRedRoutine-PushGroundBall} 基本一致，所有发射相关动作跳过。
 * 每段路径终点停顿（WAIT_AT_SEGMENT_END=true）便于观察。
 *
 * <p><b>差异</b>：第一条路线中只有 <b>line[0] 推球段</b>沿切线向前
 * （{@code buildPathToSecondShootTangential()}）；line[1]、line[2] 及其余各段与正式版相同。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedRoutine-PushGroundBall PathOnly", group = "AutoPath/AutoRoutine")
public class AutoRedRoutinePushGroundBallPathOnly extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    private enum RoutineState {
        START_SHOOT, PATH_TO_SHOOT_2, AIM_SHOOT_2,
        PATH_TO_SHOOT_1, AIM_SHOOT_1, PATH_BACK,
        PATH_CONTINUE, PARKING, STOP
    }

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    private final TeamColor teamColor = TeamColor.RED;
    private final Pose2d startPose = Routine_PushGroundBall_PathJsonData.startPose();

    private RoutineState currentState = RoutineState.START_SHOOT;
    private boolean parkScheduled = false;
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Routine_PushGroundBall_PathJsonData.WAIT_AT_SEGMENT_END = true;

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PushGroundBall PathOnly)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "pathAutoRoutine-PushGroundBall.pp.json [PATH ONLY]");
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
        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != RoutineState.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = !ENABLE_ALLY_ZONE_GUARD || parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, pose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive,
                        AutoParams.nearestSafePose(teamColor, pose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, pose,
                                AutoParams.nearestSafePose(teamColor, pose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (currentState) {
                    case START_SHOOT:
                        // PathOnly：跳过发射
                        currentState = RoutineState.PATH_TO_SHOOT_2;
                        break;

                    case PATH_TO_SHOOT_2:
                        // 第一条路线：仅 line[0] 推球段切线向前，line[1]/line[2] 与正式版一致
                        actionRunner.add(Routine_PushGroundBall_PathJsonData.buildPathToSecondShootTangential());
                        currentState = RoutineState.AIM_SHOOT_2;
                        break;

                    case AIM_SHOOT_2: {
                        MT1Localizer.HiveState hs = RobotPosition.getInstance().getHiveState();
                        boolean liftedSide = hs == MT1Localizer.HiveState.AUDIENCE_UP
                                || hs == MT1Localizer.HiveState.AUDIENCE_DOWN;
                        if (liftedSide) {
                            currentState = RoutineState.PATH_CONTINUE;
                        } else {
                            currentState = RoutineState.PATH_TO_SHOOT_1;
                        }
                        break;
                    }

                    case PATH_TO_SHOOT_1:
                        actionRunner.add(Routine_PushGroundBall_PathJsonData.buildPath3ToFirstShoot());
                        currentState = RoutineState.AIM_SHOOT_1;
                        break;

                    case AIM_SHOOT_1:
                        // PathOnly：跳过发射
                        currentState = RoutineState.PATH_BACK;
                        break;

                    case PATH_BACK:
                        actionRunner.add(Routine_PushGroundBall_PathJsonData.buildPath3BackToSecondShoot());
                        currentState = RoutineState.PATH_CONTINUE;
                        break;

                    case PATH_CONTINUE:
                        actionRunner.add(Routine_PushGroundBall_PathJsonData.buildPathContinue());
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

            telemetry.addData("State", currentState);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("HiveState", RobotPosition.getInstance().getHiveState());
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        chassis.stop();
        chassis.update(0, 0, 0);
    }

    private void startParking() {
        actionRunner.clear();
        actionRunner.add(Routine_PushGroundBall_PathJsonData.buildPathParkingSmart(TeamColor.RED));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
