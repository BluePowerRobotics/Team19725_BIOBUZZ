package org.firstinspires.ftc.teamcode.Auto.AutoPath.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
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
 * ShootAndPark 系列的<b>纯路径 PathOnly</b>基类：<b>强制使用 4 in 采样折线正式版</b>。
 *
 * <p>行为与完整版 {@code Auto*ShootAndParkMirrorY*} 一致，但跳过 Turret / Sweeper / 发射，
 * 只跑「原地待机 → T-3s 沿 JSON 路径走完全程」。用于在 RoadRunner 可视化里逐段核对
 * 路径与航向，段末停顿（WAIT_AT_SEGMENT_END = true）便于观察。
 *
 * <p>子类只需给出队伍颜色、起点位姿和路径 Action。
 */
public abstract class ShootAndParkPathOnlyBase extends LinearOpMode {

    /** 队伍颜色 */
    protected abstract TeamColor teamColor();

    /** 起点位姿 */
    protected abstract Pose2d startPose();

    /** 完整路径（先设置数据类的 WAIT_AT_SEGMENT_END，再构建） */
    protected abstract Action buildPath();

    /** 遥测里显示的路线名 */
    protected abstract String routeName();

    /**
     * 停靠触发阈值（ms）。默认 {@link HypParams#PARK_TIME_THRESHOLD_MS}（3 s）；
     * 停靠段较长的子类（PushGroundBall / TakeGroundBall）覆写为
     * {@link HypParams#PARK_TIME_THRESHOLD_LONG_MS}（4 s）。
     */
    protected long parkThresholdMs() {
        return HypParams.PARK_TIME_THRESHOLD_MS;
    }

    /** 状态：IDLE 待机、PARKING 行驶中、STOP 结束 */
    private enum State { IDLE, PARKING, STOP }

    private State state = State.IDLE;
    private boolean parkScheduled = false;
    private boolean zoneEscapeActive = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 本组 PathOnly 固定跑 4 in 采样折线正式版（两个对比开关都清零，避免 Dashboard 残留）
        PathEngine.USE_TYPED_SPLINE = false;
        PathEngine.USE_PEDRO_SPLINE = false;

        ActionRunner actionRunner = new ActionRunner();
        Chassis chassis = new Chassis(hardwareMap, teamColor(), actionRunner, telemetry,
                startPose(), false, true);
        MecanumDrive drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly, 4in sampled)");
        telemetry.addData("Team", teamColor());
        telemetry.addData("Route", routeName());
        telemetry.addData("Renderer", PathEngine.mode());
        telemetry.update();

        AutoStartOptions.reset();
        while (opModeInInit()) {
            AutoStartOptions.update(gamepad1);
            telemetry.update();
        }
        waitForStart();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // 剩 3 s → 调度整段 JSON 路径
            if (!parkScheduled && remainingMs <= parkThresholdMs()) {
                actionRunner.clear();
                actionRunner.add(buildPath());
                parkScheduled = true;
                state = State.PARKING;
            }

            // 盟友活动区守卫：AutoRoutine 组默认关闭（保留代码，useAllyZoneGuardInAutoRoutine = false）
            Pose2d guardPose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = !AutoParams.useAllyZoneGuardInAutoRoutine
                    || parkScheduled || !AutoParams.useAllyZones
                    ? null
                    : AutoParams.firstConflictingZone(teamColor(), guardPose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                actionRunner.clear();
                actionRunner.add(new GoToStopPose(teamColor(), drive,
                        AutoParams.nearestSafePose(teamColor(), guardPose, matchMs),
                        RoutineRoutes.outerLaneVia(teamColor(), guardPose,
                                AutoParams.nearestSafePose(teamColor(), guardPose, matchMs))));
            } else if (conflict == null) {
                zoneEscapeActive = false;
            }

            if (!actionRunner.isBusy() && !zoneEscapeActive) {
                switch (state) {
                    case PARKING:
                        state = State.STOP;
                        break;
                    case IDLE:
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
