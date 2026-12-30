package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * <b>固定路线 PathOnly</b> 程序基类：只跑底盘路线，不建炮台 / 集球器、不瞄准、不发射。
 *
 * <h3>用途</h3>
 * 在 RoadRunner 可视化与实机上逐段核对「比赛程序实际会走的路径」，与完整版程序保持
 * 1:1 对应（同名 + 后缀 {@code PathOnly}）。
 *
 * <h3>行为</h3>
 * <ol>
 *   <li>初始化：只实例化 {@link Chassis}（底盘 + 定位），起点位姿由子类给出；</li>
 *   <li>开局后原地待机；</li>
 *   <li>剩余时间降到 {@link #parkThresholdMs()} 时，把 {@link #buildParkPath()} 入队并跑完即结束；</li>
 *   <li>可选的盟友活动区守卫（默认关闭）：闯入即中断并绕外车道直奔最近安全点。</li>
 * </ol>
 *
 * <p>与旧的 {@code ShootAndParkPathOnlyBase} 的差别：不再持有 {@code AutoStartOptions}
 * 手柄选项（PathOnly 只用 Dashboard 静态参数），路线统一从
 * {@link org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes} 取。
 */
public abstract class FixedRouteOnlyBase extends LinearOpMode {

    /** 队伍颜色。 */
    protected abstract TeamColor teamColor();

    /** 程序名（遥测显示，同时代表路线名）。 */
    protected abstract String programName();

    /** 起点位姿。 */
    protected abstract Pose2d startPose();

    /** 待机结束后要跑的整段路线（通常是一条 {@code AutoRoutes.route(...)}）。 */
    protected abstract Action buildParkPath();

    /**
     * 停靠触发阈值（ms）。默认 {@link HypParams#PARK_TIME_THRESHOLD_MS}；
     * 长路径族（PushGroundBall / TakeGroundBall）覆写为
     * {@link HypParams#PARK_TIME_THRESHOLD_LONG_MS}。
     */
    protected long parkThresholdMs() {
        return HypParams.PARK_TIME_THRESHOLD_MS;
    }

    /** 是否启用盟友活动区守卫：默认关闭，仅供逐程序单独启用。 */
    protected boolean enableAllyZoneGuard() {
        return false;
    }

    /** 路线数据类的静态开关（如段末停稳）在这里设置，供 {@link #buildParkPath()} 之前调用。 */
    protected void applyRouteDefaults() {
    }

    /**
     * 停靠前的分段路线：返回 {@code null} 表示序列已结束（子类自己维护游标）。
     *
     * <p>默认没有分段（多数 PathOnly 程序开局即原地待机，直到停靠窗口）。
     */
    protected Action nextPreParkAction() {
        return null;
    }

    private enum State { IDLE, RUNNING, STOP }

    private State state = State.IDLE;
    private boolean parkScheduled;
    private boolean zoneEscapeActive;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ActionRunner actionRunner = new ActionRunner();
        Chassis chassis = new Chassis(hardwareMap, teamColor(), actionRunner, telemetry,
                startPose(), false, false);
        MecanumDrive drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly)");
        telemetry.addData("Team", teamColor());
        telemetry.addData("Route", programName());
        telemetry.update();

        waitForStart();

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        try {
            while (opModeIsActive() && state != State.STOP) {
                RobotPosition.getInstance().update();

                long matchMs = (long) matchTime.milliseconds();
                long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

                // ===== 到达停靠窗口：入队整段路线并跑完 =====
                if (!parkScheduled && remainingMs <= parkThresholdMs()) {
                    actionRunner.clear();
                    applyRouteDefaults();
                    actionRunner.add(buildParkPath());
                    parkScheduled = true;
                    state = State.RUNNING;
                }

                // ===== 盟友活动区守卫（默认关闭）=====
                Pose2d guardPose = RobotPosition.getInstance().getPose2d();
                AutoParams.AllyZone conflict = !enableAllyZoneGuard() || parkScheduled
                        || !AutoParams.useAllyZones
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

                if (!actionRunner.isBusy() && !zoneEscapeActive && state == State.RUNNING) {
                    state = State.STOP;
                }

                // ===== 停靠前的分段路线（状态机型 PathOnly 用，例如固定路线缓存）=====
                if (!parkScheduled && !actionRunner.isBusy() && !zoneEscapeActive) {
                    Action next = nextPreParkAction();
                    if (next != null) {
                        actionRunner.add(next);
                    }
                }

                actionRunner.update();

                Pose2d pose = RobotPosition.getInstance().getPose2d();
                telemetry.addData("State", state);
                telemetry.addData("Remaining(ms)", remainingMs);
                telemetry.addData("x", pose.position.x);
                telemetry.addData("y", pose.position.y);
                telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
                telemetry.update();

                idle();
            }
        } finally {
            RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
            chassis.stop();
            chassis.update(0, 0, 0);
        }
    }

    /** 供子类复用：按路线键构建本队版本的路线。 */
    protected Action route(org.firstinspires.ftc.teamcode.Auto.Route.RouteKey key) {
        return org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes.route(key, teamColor());
    }
}
