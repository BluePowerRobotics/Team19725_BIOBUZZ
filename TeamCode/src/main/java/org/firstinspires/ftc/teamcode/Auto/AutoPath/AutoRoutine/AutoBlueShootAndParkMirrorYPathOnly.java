package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY.ShootAndParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 蓝队极简自动 PathOnly —— MirrorY 起点，原地待机 + 最后 3.5s 停靠。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueShootAndParkMirrorY PathOnly", group = "AutoPath/AutoRoutine")
public class AutoBlueShootAndParkMirrorYPathOnly extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    public static long SHOOT_DELAY_MS = 5000;
    public static int START_SHOTS = 4;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;

    private final TeamColor teamColor = TeamColor.BLUE;
    private final Pose2d startPose = ShootAndParkMirrorYPathJsonData.startPoseBlue();
    private final Pose2d stopPose = HypParams.StopPoseBlueMirrorY;

    private enum State { IDLE, PARKING, STOP }
    private State state = State.IDLE;
    private boolean parkScheduled = false;
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly MirrorY)");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "idle -> park [PATH ONLY - shoot skipped]");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Auto Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                actionRunner.clear();
                // 固定停靠：按 pathShootAndParkMirrorY.pp.json（蓝方中心对称 MirrorY，PathOnly 版）
                ShootAndParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = false;
                actionRunner.add(ShootAndParkMirrorYPathJsonData.buildPathBlue());
                parkScheduled = true;
                state = State.PARKING;
            }

            Pose2d guardPose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = !ENABLE_ALLY_ZONE_GUARD || parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor, guardPose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, AutoParams.nearestSafePose(teamColor, guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor, guardPose, AutoParams.nearestSafePose(teamColor, guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }
            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (state) {
                    case IDLE:
                        break;
                    case PARKING:
                        state = State.STOP;
                        break;
                    case STOP:
                    default:
                        break;
                }
            }

            actionRunner.update();

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", state);
            telemetry.addData("Match(ms)", matchMs);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        chassis.stop();
        chassis.update(0, 0, 0);
    }
}
