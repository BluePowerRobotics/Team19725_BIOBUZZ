package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.Routine.AutoRoutine_PathJsonData;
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
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 红队自动阶段 —— 规定路线（AutoRoutine）。
 *
 * <p><b>路线取自 {@code Auto/AutoAllPath/path1.pp.json} 与 {@code path3new.pp.json}</b>：
 * <pre>
 *   开局原地瞄准发射 × START_SHOTS
 *     → path1.pp.json path[0]+[1] 到第二发射点 (36, 115)
 *       ├─ 检测到 HIVE 抬升侧 → 原地瞄准发射 → path1.pp.json path[2-4]
 *       └─ 未检测到抬升侧 → path3new.pp.json 去第一发射点 (45, 21) → 原地瞄准发射
 *                            → path3new.pp.json 原路返回 (36, 115) → path1.pp.json path[2-4]
 *     → 停靠
 * </pre>
 *
 * <p>路径数据集中在 {@link PathJsonData}；盟友禁区守卫、时间阈值停靠逻辑沿用旧版。
 */
@Autonomous(name = "AutoRedRoutine-C", group = "AutoConservative")
public class AutoRedRoutine extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = true;

    /** 规定路线状态机 */
    private enum RoutineState {
        /** 起点原地瞄准发射 */
        START_SHOOT,
        /** path1.pp.json line[0] + line[1] → 第二发射点 (36, 115) */
        PATH_TO_SHOOT_2,
        /** 到达第二发射点后原地瞄准发射 */
        AIM_SHOOT_2,
        /** path3new.pp.json → 第一发射点 (45, 21) */
        PATH_TO_SHOOT_1,
        /** 到达第一发射点后原地瞄准发射 */
        AIM_SHOOT_1,
        /** path3new.pp.json 原路返回第二发射点 (36, 115) */
        PATH_BACK,
        /** path1.pp.json path[2-3] 继续走到 line[3] 终点 */
        PATH_CONTINUE,
        /** 沿 path1.pp.json line[4] 停靠 */
        PARKING,
        /** 结束 */
        STOP
    }

    /** 开局发射的发数（等于预载球数），Dashboard 可实时调整 */
    public static int START_SHOTS = 4;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（红方） */
    private final TeamColor teamColor = TeamColor.RED;
    /** path1.pp.json 起点（替代 HypParams.startPoseRed） */
    private final Pose2d startPose = AutoRoutine_PathJsonData.startPose();

    private RoutineState currentState = RoutineState.START_SHOOT;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    /** 是否已做过一次 HIVE 换侧（只换一次，避免来回换） */
    private boolean hiveSwapped = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 实际程序：每段路径终点不停顿，直接接下一个 Action（自动瞄准发射等）
        AutoRoutine_PathJsonData.WAIT_AT_SEGMENT_END = false;

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Route", "path1.pp.json: shoot → path[0-1] → (36,115) 分支 → path[2-4] → park");
        telemetry.addData("Start Pose", "(" + startPose.position.x + "," + startPose.position.y
                + ") heading=" + Math.toDegrees(startPose.heading.toDouble()) + "°");
        telemetry.update();

        // ===== waitForStart 之前：gamepad1.X 切换「开局是否先发射」（默认 true）=====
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
                            actionRunner.add(FixedShootAction.opening(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.ROUTINE_START));
                            shotsFired = START_SHOTS;
                        }
                        currentState = RoutineState.PATH_TO_SHOOT_2;
                        break;

                    case PATH_TO_SHOOT_2:
                        sweeper.raiseShovelIfNotUp();  // 前往发射点途中抬铲（已抬起则不改变）
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                AutoRoutine_PathJsonData.buildPathToSecondShoot(),
                                () -> AutoRoutine_PathJsonData.buildPathToSecondShoot(), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.AIM_SHOOT_2;
                        break;

                    case AIM_SHOOT_2: {
                        // 判断 HIVE 是否处于抬升侧（AUDIENCE_UP / AUDIENCE_DOWN 任一）
                        MT1Localizer.HiveState hs = RobotPosition.getInstance().getHiveState();
                        boolean liftedSide = hs == MT1Localizer.HiveState.AUDIENCE_UP
                                || hs == MT1Localizer.HiveState.AUDIENCE_DOWN;
                        if (liftedSide) {
                            // 抬升侧：原地瞄准发射后继续走 path1.pp.json 后半段
                            actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.SECOND_SHOOT));
                            currentState = RoutineState.PATH_CONTINUE;
                        } else {
                            // 非抬升侧：绕去 path3new.pp.json 的第一发射点
                            currentState = RoutineState.PATH_TO_SHOOT_1;
                        }
                        break;
                    }

                    case PATH_TO_SHOOT_1:
                        sweeper.raiseShovelIfNotUp();  // 前往发射点途中抬铲（已抬起则不改变）
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                AutoRoutine_PathJsonData.buildPath3ToFirstShoot(),
                                () -> AutoRoutine_PathJsonData.buildPath3ToFirstShoot(), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.AIM_SHOOT_1;
                        break;

                    case AIM_SHOOT_1:
                        // 到达第一发射点后原地瞄准发射一次
                        actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper, FixedShootAction.JsonPoint.FIRST_SHOOT));
                        currentState = RoutineState.PATH_BACK;
                        break;

                    case PATH_BACK:
                        sweeper.raiseShovelIfNotUp();  // 前往发射点途中抬铲（已抬起则不改变）
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                AutoRoutine_PathJsonData.buildPath3BackToSecondShoot(),
                                () -> AutoRoutine_PathJsonData.buildPath3BackToSecondShoot(), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.PATH_CONTINUE;
                        break;

                    case PATH_CONTINUE:
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                AutoRoutine_PathJsonData.buildPathContinue(),
                                () -> AutoRoutine_PathJsonData.buildPathContinue(), matchTime, ENABLE_ALLY_ZONE_GUARD));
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

    /** 清空动作队列并沿 path1.pp.json 最后一段（line[4]）停靠（只执行一次）。 */
    private void startParking() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(AutoRoutine_PathJsonData.buildPathParkingSmart(TeamColor.RED));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
