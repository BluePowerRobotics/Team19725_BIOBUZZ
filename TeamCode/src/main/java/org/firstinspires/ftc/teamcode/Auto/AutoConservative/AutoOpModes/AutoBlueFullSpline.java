package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.AllyZoneHoldAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.SplineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.AutoActionGeneral.AutoActions.EatAction;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoStartOptions;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.List;

/**
 * 蓝队自动阶段 —— <b>样线路径（Full Spline）</b>。
 *
 * <p>与 {@link AutoBlueRoutine} 流程相同，但所有行驶段改用 RoadRunner {@code splineTo}
 * 生成平滑样线，并经过<b>用户指定的固定途经点</b>绕开 Hive 禁线。
 *
 * <p>所有位姿/点均为红队中心对称 (x,y)→(-x,-y)、heading → heading + π：
 *
 * <pre>
 *   起点原地瞄准发射 × {@link #START_SHOTS}
 *     → 样线：起点 → (-24,36) → 取球点1
 *     → 吃球 → 样线：取球点1 → (-48,12) → 原地瞄准发射
 *     → 样线：(-48,12) → (24,0) → 取球点2
 *     → 吃球 → 样线：取球点2 → (48,12) → 原地瞄准发射
 *     → 前往固定停靠位姿
 * </pre>
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueFullSpline", group = "AutoConservative")
public class AutoBlueFullSpline extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = true;

    /** 开局发射的发数 */
    public static int START_SHOTS = 4;

    /** 蓝队起始位姿 */
    private final Pose2d startPose = HypParams.startPoseBlue;
    /** 蓝队固定停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseBlue;
    /** 队伍颜色 */
    private final TeamColor teamColor = TeamColor.BLUE;

    // ===== 用户指定的途经点 / 发射点（红队中心对称） =====
    /** 第一次绕开 Hive 禁线的途经点 */
    public static double WAYPOINT_1_X = -24, WAYPOINT_1_Y = 36;
    /** 第一次样线的切线航向（朝下方取球点平滑转弯） */
    public static double WAYPOINT_1_HEADING = Math.PI / 2;

    /** 第一发射区域目标点（样线终点） */
    public static double SHOOT_1_X = -48, SHOOT_1_Y = 12;
    /** 第一发射区域到达航向（朝左侧 BlueAudienceUp 球门） */
    public static double SHOOT_1_HEADING = 0;

    /** 第二次经 Hive 底部的途经点 */
    public static double WAYPOINT_2_X = 24, WAYPOINT_2_Y = 0;
    /** 第二次样线的切线航向（朝左下方取球点平滑转弯） */
    public static double WAYPOINT_2_HEADING = 0;

    /** 第二发射区域目标点（样线终点） */
    public static double SHOOT_2_X = 48, SHOOT_2_Y = 12;
    /** 第二发射区域到达航向（朝右侧 BlueAudienceDown 球门） */
    public static double SHOOT_2_HEADING = Math.PI;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 取球点 1 底盘中心目标（铲尖对准 HypParams.EatPoint1Blue） */
    private Pose2d eat1Target;
    /** 取球点 2 底盘中心目标（铲尖对准 HypParams.EatPoint2Blue） */
    private Pose2d eat2Target;

    private enum State { START_SHOOT, TO_EAT_1, EAT_1, TO_SHOOT_1, AIM_1,
                         TO_EAT_2, EAT_2, TO_SHOOT_2, AIM_2, PARKING, STOP }

    private State currentState = State.START_SHOOT;
    private int shotsFired;
    private boolean parkScheduled;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        // 预先计算两个取球点的底盘中心目标位姿
        Pose2d cur = RobotPosition.getInstance().getPose2d();
        eat1Target = ChassisGeometry.centerPoseFromShovelFrontTarget(
                HypParams.EatPoint1Blue.getX(), HypParams.EatPoint1Blue.getY(),
                cur.position.x, cur.position.y);
        eat2Target = ChassisGeometry.centerPoseFromShovelFrontTarget(
                HypParams.EatPoint2Blue.getX(), HypParams.EatPoint2Blue.getY(),
                cur.position.x, cur.position.y);

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (GP1.X)", AutoStartOptions.startShoot());
            telemetry.update();
        }
        waitForStart();

        final boolean startShoot = AutoStartOptions.startShoot();
        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && currentState != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;
            Pose2d pose = RobotPosition.getInstance().getPose2d();

            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                        RoutineRoutes.outerLaneVia(teamColor, pose, stopPose)));
                parkScheduled = true;
                currentState = State.PARKING;
            }

            if (!actionRunner.isBusy()) {
                switch (currentState) {
                    case START_SHOOT:
                        if (startShoot && shotsFired < START_SHOTS) {
                            actionRunner.add(FixedShootAction.opening(drive, turretBig, turretSmall, sweeper));
                            shotsFired = START_SHOTS;
                        }
                        currentState = State.TO_EAT_1;
                        break;

                    case TO_EAT_1:
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new SplineMoveAction(eat1Target, sweeper,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(WAYPOINT_1_X, WAYPOINT_1_Y, WAYPOINT_1_HEADING),
                                        SplineMoveAction.Segment.of(eat1Target.position.x, eat1Target.position.y, eat1Target.heading.toDouble())
                                )),
                                () -> new SplineMoveAction(eat1Target, sweeper,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(WAYPOINT_1_X, WAYPOINT_1_Y, WAYPOINT_1_HEADING),
                                        SplineMoveAction.Segment.of(eat1Target.position.x, eat1Target.position.y, eat1Target.heading.toDouble())
                                )), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = State.EAT_1;
                        break;

                    case EAT_1:
                        actionRunner.add(new EatAction(sweeper));
                        currentState = State.TO_SHOOT_1;
                        break;

                    case TO_SHOOT_1:
                        sweeper.raiseShovelIfNotUp();
                        Pose2d shoot1Pose = new Pose2d(SHOOT_1_X, SHOOT_1_Y, SHOOT_1_HEADING);
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new SplineMoveAction(shoot1Pose, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(SHOOT_1_X, SHOOT_1_Y, SHOOT_1_HEADING)
                                )),
                                () -> new SplineMoveAction(shoot1Pose, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(SHOOT_1_X, SHOOT_1_Y, SHOOT_1_HEADING)
                                )), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = State.AIM_1;
                        break;

                    case AIM_1:
                        actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper));
                        currentState = State.TO_EAT_2;
                        break;

                    case TO_EAT_2:
                        Pose2d fromShoot1 = RobotPosition.getInstance().getPose2d();
                        // 先从 ShootPoint1 姿态平滑进入样线路径（让样线起点自然衔接）
                        List<SplineMoveAction.Segment> segs = new java.util.ArrayList<>();
                        segs.add(SplineMoveAction.Segment.of(WAYPOINT_2_X, WAYPOINT_2_Y, WAYPOINT_2_HEADING));
                        segs.add(SplineMoveAction.Segment.of(eat2Target.position.x, eat2Target.position.y, eat2Target.heading.toDouble()));
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new SplineMoveAction(eat2Target, sweeper, segs),
                                () -> new SplineMoveAction(eat2Target, sweeper, segs), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = State.EAT_2;
                        break;

                    case EAT_2:
                        actionRunner.add(new EatAction(sweeper));
                        currentState = State.TO_SHOOT_2;
                        break;

                    case TO_SHOOT_2:
                        sweeper.raiseShovelIfNotUp();
                        Pose2d shoot2Pose = new Pose2d(SHOOT_2_X, SHOOT_2_Y, SHOOT_2_HEADING);
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new SplineMoveAction(shoot2Pose, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(SHOOT_2_X, SHOOT_2_Y, SHOOT_2_HEADING)
                                )),
                                () -> new SplineMoveAction(shoot2Pose, null,
                                SplineMoveAction.path(
                                        SplineMoveAction.Segment.of(SHOOT_2_X, SHOOT_2_Y, SHOOT_2_HEADING)
                                )), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = State.AIM_2;
                        break;

                    case AIM_2:
                        actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper));
                        currentState = State.PARKING;
                        break;

                    case PARKING:
                        // 发射 Action 跑完后（队列空）才收炮台并停靠：
                        // 若与发射动作同帧置 parkScheduled，每帧的 updateStow 会把发射指令覆盖掉
                        if (!parkScheduled) {
                            turretBig.updateManualStartPose();
                            turretSmall.updateManualStartPose();
                            actionRunner.add(new GoToStopPose(teamColor, drive, stopPose,
                                    RoutineRoutes.outerLaneVia(teamColor, RobotPosition.getInstance().getPose2d(), stopPose)));
                            parkScheduled = true;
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

            telemetry.addData("State", currentState);
            telemetry.addData("Shots", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("x / y / heading(deg)",
                    "%.1f / %.1f / %.0f",
                    pose.position.x, pose.position.y,
                    Math.toDegrees(pose.heading.toDouble()));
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
