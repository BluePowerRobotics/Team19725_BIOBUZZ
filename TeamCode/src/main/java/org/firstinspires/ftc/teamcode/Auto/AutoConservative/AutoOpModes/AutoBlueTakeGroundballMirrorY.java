package org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoOpModes;

import org.firstinspires.ftc.teamcode.utility.ApproachPreloadAction;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.AllyZoneHoldAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.RoutineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.AutoConservative.AutoActions.SweepMoveAction;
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
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 蓝队自动阶段 —— <b>规定路线 + 地面吸球（AutoRoutine · y 轴镜像起点）</b>。
 *
 * <p>与 {@link AutoBlueTakeGroundball} 执行流程 / 目标点完全一致，唯一区别是
 * 起始位姿为 {@link HypParams#startPoseBlueMirrorY}（原起点关于 y 轴镜像，x 取反）。
 * 适用于从场地右上区域 (x=+41.3, y=+55) 出发、带地面吸球阶段的自动。
 */
@Disabled
@Autonomous(name = "AutoBlueTakeGroundballMirrorY-C", group = "AutoConservative")
public class AutoBlueTakeGroundballMirrorY extends LinearOpMode {

    /**
     * 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，各程序互不影响，
     * 可在不改动任何全局参数的情况下单独开启 / 关闭本程序的禁区守卫。
     */
    public static boolean ENABLE_ALLY_ZONE_GUARD = true;

    /** 规定路线状态机 */
    private enum RoutineState {
        START_SHOOT, TO_EAT, EATING, AIM, TO_SHOOT_2,
        TAKE_GROUNDBALL, TO_SWEEP_START, SWEEPING, PARKING, STOP
    }

    /** 开局发射的发数（等于预载球数），Dashboard 可实时调整 */
    public static int START_SHOTS = 4;
    /** 第二次循环前往发射点时改为去第一发射区域 */
    public static boolean SECOND_CYCLE_FIRST_AREA = false;
    /** 循环数驱动发射区域切换模式 */
    public static int AREA_CYCLE_MODE = 0;

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（蓝方） */
    private final TeamColor teamColor = TeamColor.BLUE;
    /** 蓝队起始位姿的 y 轴镜像：(41.3, 55, π) */
    private final Pose2d startPose = HypParams.startPoseBlueMirrorY;
    /** 蓝队 MirrorY 专用停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseBlueMirrorY;
    /** 固定预瞄准球门 */
    private final Pose2d fixedGoal = HypParams.BlueAudienceUp;
    /** 地面吸球起点（蓝方） */
    private final Pose2d groundSweepStart = HypParams.GroundSweepStartBlue;
    /** 地面吸球终点（蓝方） */
    private final Pose2d groundSweepEnd = HypParams.GroundSweepEndBlue;

    private RoutineState currentState = RoutineState.START_SHOOT;
    private int shotsFired = 0;
    private boolean parkScheduled = false;
    private int round = 1;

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
        telemetry.addData("Route", "fixed: eat1 -> shoot2 -> eat2 -> shoot2 -> sweep -> park");
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.addData("Start Shoot (gamepad1.X)", AutoStartOptions.startShoot());
            telemetry.addData("2nd Cycle First Area (gamepad1.Y)",
                    SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea());
            telemetry.addData("Area Cycle Mode (gamepad1.A)", AutoStartOptions.areaCycleModeName(areaCycleMode()));
            telemetry.update();
        }
        waitForStart();

        // MirrorY 组不做开局视觉复位：直接用 Pinpoint 里程计做全场定位
        // （起点位姿由 Chassis 构造时注入，之后由 RobotPosition.update() 每帧推进）。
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
                switch (currentState) {
                    case START_SHOOT:
                        if (startShoot && shotsFired < START_SHOTS) {
                            actionRunner.add(FixedShootAction.opening(drive, turretBig, turretSmall, sweeper));
                            shotsFired = START_SHOTS;
                        } else {
                            currentState = RoutineState.TO_EAT;
                        }
                        break;

                    case TO_EAT:
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new RoutineMoveAction(teamColor,
                                fixedEatPose(round == 1 ? HypParams.EatPoint1Blue : HypParams.EatPoint2Blue),
                                sweeper),
                                () -> new RoutineMoveAction(teamColor,
                                fixedEatPose(round == 1 ? HypParams.EatPoint1Blue : HypParams.EatPoint2Blue),
                                sweeper), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.EATING;
                        break;

                    case EATING:
                        actionRunner.add(new EatAction(sweeper));
                        currentState = RoutineState.TO_SHOOT_2;
                        break;

                    case AIM:
                        actionRunner.add(new FixedShootAction(drive, turretBig, turretSmall, sweeper));
                        if (round == 1) {
                            round = 2;
                            currentState = RoutineState.TO_EAT;
                        } else {
                            currentState = RoutineState.TAKE_GROUNDBALL;
                        }
                        break;

                    case TO_SHOOT_2:
                        sweeper.raiseShovelIfNotUp();
                        boolean toFirst = false;
                        int mode = areaCycleMode();
                        if (mode != AutoStartOptions.AREA_CYCLE_MODE_OFF) {
                            boolean isEven = round % 2 == 0;
                            switch (mode) {
                                case AutoStartOptions.AREA_CYCLE_MODE_EVEN:  toFirst = isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_ODD:   toFirst = !isEven; break;
                                case AutoStartOptions.AREA_CYCLE_MODE_EVERY: toFirst = isEven; break;
                            }
                        } else if (round >= 2 && secondCycleFirstArea()) {
                            toFirst = true;
                        }
                        Pose2d shootPose = toFirst
                                ? fixedShootPose(HypParams.ShootFirstAreaBlue)
                                : fixedShootPose(HypParams.ShootSecondAreaBlue);
                        actionRunner.add(new ApproachPreloadAction(new AllyZoneHoldAction(teamColor, drive, new RoutineMoveAction(teamColor, shootPose, null), () -> new RoutineMoveAction(teamColor, shootPose, null), matchTime, ENABLE_ALLY_ZONE_GUARD), turretBig, turretSmall, shootPose));
                        currentState = RoutineState.AIM;
                        break;

                    case TAKE_GROUNDBALL:
                        sweeper.setShovelDown();
                        sweeper.setEat();
                        sweeper.update();
                        currentState = RoutineState.TO_SWEEP_START;
                        break;

                    case TO_SWEEP_START:
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new RoutineMoveAction(teamColor, groundSweepStart, null),
                                () -> new RoutineMoveAction(teamColor, groundSweepStart, null), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.SWEEPING;
                        break;

                    case SWEEPING:
                        actionRunner.add(new AllyZoneHoldAction(teamColor, drive,
                                new SweepMoveAction(teamColor, groundSweepEnd, sweeper),
                                () -> new SweepMoveAction(teamColor, groundSweepEnd, sweeper), matchTime, ENABLE_ALLY_ZONE_GUARD));
                        currentState = RoutineState.PARKING;
                        break;

                    case PARKING:
                        // 停靠阶段炮台复位到手动起始姿态：yaw 朝车头 (0 rad)、俯仰 0.5、飞轮停、扳机关
                        turretBig.updateManualStartPose();
                        turretSmall.updateManualStartPose();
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

            // 停靠阶段炮台复位：停靠一旦调度，每帧都把炮台拉回手动起始姿态。
            // 只在 PARKING 状态里下发一帧是无效的——停靠行驶全程炮台会保持瞄准位姿，
            // 而最后一帧的回正又会立刻被收尾的 turretBig/turretSmall.stop() / 循环退出吞掉
            // （yaw 是位置闭环，功率一归零就停在原处，只有舵机俯仰会被保持）。
            if (parkScheduled) {
                turretBig.updateManualStartPose();
                turretSmall.updateManualStartPose();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", currentState);
            telemetry.addData("Start Shoot", startShoot);
            telemetry.addData("Shots fired", shotsFired + "/" + START_SHOTS);
            telemetry.addData("Remaining(ms)", remainingMs);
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

    private Pose2d fixedEatPose(Vector2D eatPoint) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        return ChassisGeometry.centerPoseFromShovelFrontTarget(
                eatPoint.getX(), eatPoint.getY(),
                current.position.x, current.position.y);
    }

    private Pose2d fixedShootPose(ConvexPolygon area) {
        Vector2D nearest = area.getVertex(0);
        double minDistSq = nearest.getX() * nearest.getX() + nearest.getY() * nearest.getY();
        for (int i = 1; i < area.getVertexCount(); i++) {
            Vector2D v = area.getVertex(i);
            double distSq = v.getX() * v.getX() + v.getY() * v.getY();
            if (distSq < minDistSq) {
                minDistSq = distSq;
                nearest = v;
            }
        }
        double heading = Math.atan2(
                fixedGoal.position.y - nearest.getY(),
                fixedGoal.position.x - nearest.getX());
        return new Pose2d(nearest.getX(), nearest.getY(), heading);
    }

    private boolean secondCycleFirstArea() {
        return SECOND_CYCLE_FIRST_AREA || AutoStartOptions.secondCycleFirstArea();
    }

    private int areaCycleMode() {
        int opt = AutoStartOptions.getAreaCycleMode();
        return opt != AutoStartOptions.AREA_CYCLE_MODE_OFF ? opt : AREA_CYCLE_MODE;
    }

    private void startParking() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(new GoToStopPose(teamColor, drive, stopPose, RoutineRoutes.outerLaneVia(teamColor, RobotPosition.getInstance().getPose2d(), stopPose)));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }
}
