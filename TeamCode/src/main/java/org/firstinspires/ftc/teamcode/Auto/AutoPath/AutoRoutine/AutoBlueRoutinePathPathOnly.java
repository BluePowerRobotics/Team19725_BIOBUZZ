package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.Routine.AutoRoutine_PathJsonData;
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
 * 蓝队规定路线 —— PathOnly（仅底盘路径规划，无 Turret/Sweeper/发射）。
 *
 * <p>路径与分支逻辑与 {@link org.firstinspires.ftc.teamcode.Auto.AutoRoutine.AutoBlueRoutinePath}
 * （= {@code AutoRedRoutine} 的中心对称）完全一致，所有发射动作跳过。
 * 每段路径终点停顿（WAIT_AT_SEGMENT_END=true）便于观察。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueRoutine-Path PathOnly", group = "AutoPath/AutoRoutine")
public class AutoBlueRoutinePathPathOnly extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    /** PathOnly 规定路线状态机 */
    private enum RoutineState {
        /** 起点原地瞄准发射（PathOnly：跳过） */
        START_SHOOT,
        /** line[0] + line[1] → 蓝方第二发射点 (43, 36) */
        PATH_TO_SHOOT_2,
        /** 到达第二发射点后判定抬升侧（PathOnly：不发射） */
        AIM_SHOOT_2,
        /** path3new → 蓝方第一发射点 (-51, 27) */
        PATH_TO_SHOOT_1,
        /** 到达第一发射点（PathOnly：不发射） */
        AIM_SHOOT_1,
        /** path3new 原路返回 */
        PATH_BACK,
        /** line[2] + line[3] */
        PATH_CONTINUE,
        /** line[4] 停靠 */
        PARKING,
        /** 结束 */
        STOP
    }

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    /** 队伍颜色（蓝方） */
    private final TeamColor teamColor = TeamColor.BLUE;
    /** 蓝方起点 = 红方起点中心对称 */
    private final Pose2d startPose = AutoRoutine_PathJsonData.startPoseBlue();

    private RoutineState currentState = RoutineState.START_SHOOT;
    private boolean parkScheduled = false;
    /** 是否正在执行禁区脱困 */
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // PathOnly 程序：每段路径终点停顿（便于观察 / 验证各段到达位姿）
        AutoRoutine_PathJsonData.WAIT_AT_SEGMENT_END = true;

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly, BLUE)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "path1(blue) [PATH ONLY]");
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
                        // PathOnly：跳过发射，直接开始第一路径段
                        currentState = RoutineState.PATH_TO_SHOOT_2;
                        break;

                    case PATH_TO_SHOOT_2:
                        actionRunner.add(AutoRoutine_PathJsonData.buildPathToSecondShootBlue());
                        currentState = RoutineState.AIM_SHOOT_2;
                        break;

                    case AIM_SHOOT_2: {
                        // PathOnly：不发射，但仍需读 HIVE 抬升侧决定后续走哪条路径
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
                        actionRunner.add(AutoRoutine_PathJsonData.buildPath3ToFirstShootBlue());
                        currentState = RoutineState.AIM_SHOOT_1;
                        break;

                    case AIM_SHOOT_1:
                        // PathOnly：跳过发射
                        currentState = RoutineState.PATH_BACK;
                        break;

                    case PATH_BACK:
                        actionRunner.add(AutoRoutine_PathJsonData.buildPath3BackToSecondShootBlue());
                        currentState = RoutineState.PATH_CONTINUE;
                        break;

                    case PATH_CONTINUE:
                        actionRunner.add(AutoRoutine_PathJsonData.buildPathContinueBlue());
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

    /** 清空动作队列并沿 line[4] 蓝方停靠段行驶（只执行一次）。 */
    private void startParking() {
        actionRunner.clear();
        actionRunner.add(AutoRoutine_PathJsonData.buildPathParkingSmart(TeamColor.BLUE));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
