package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;

import java.util.ArrayList;
import java.util.List;

/**
 * 「样线路径（Full Spline）」家族基类。
 *
 * <pre>
 *   起点原地爆发发射 ×{@link #startShots}
 *     → 样线：起点 → 途经点1 → 取球点1 → 吃球
 *     → 样线：→ 发射点1（车头预瞄球门） → 单发
 *     → 样线：→ 途经点2 → 取球点2 → 吃球
 *     → 样线：→ 发射点2 → 单发
 *     → 前往固定停靠位姿
 * </pre>
 *
 * <p><b>Dashboard 参数一律以红方坐标为基准</b>，蓝方按原点中心对称自动换算
 * （{@code (x,y,θ) → (-x,-y,θ+π)}），因此红蓝两条路线天然对称，改红方参数即同时改蓝方。
 *
 * <p>本程序不发 STOP —— 停靠完成后原地待机到比赛结束（与旧实现一致），
 * 这样收尾存位姿的时机仍在比赛结束。
 */
@Config
public abstract class FullSplineBase extends AutoOpModeBase {

    /** 第一次绕开 Hive 禁线的途经点（红方坐标）。 */
    public static double waypoint1X = 24, waypoint1Y = -36;
    /** 第一次样线的切线航向（红方坐标）。 */
    public static double waypoint1Heading = -Math.PI / 2;

    /** 第一发射点（样线终点，红方坐标）。 */
    public static double shoot1X = 48, shoot1Y = -12;
    /** 第一发射点到达航向（红方坐标）。 */
    public static double shoot1Heading = Math.PI;

    /** 第二次经 Hive 底部的途经点（红方坐标）。 */
    public static double waypoint2X = -24, waypoint2Y = 0;
    /** 第二次样线的切线航向（红方坐标）。 */
    public static double waypoint2Heading = Math.PI;

    /** 第二发射点（样线终点，红方坐标）。 */
    public static double shoot2X = -48, shoot2Y = -12;
    /** 第二发射点到达航向（红方坐标）。 */
    public static double shoot2Heading = 0;

    /** 状态机。 */
    private enum State {
        START_SHOOT, TO_EAT_1, EAT_1, TO_SHOOT_1, AIM_1,
        TO_EAT_2, EAT_2, TO_SHOOT_2, AIM_2, PARKING, STOP
    }

    private State currentState = State.START_SHOOT;
    private int shotsFired;

    /** 取球点 1 底盘中心目标（铲尖对准取球点）。 */
    private Pose2d eat1Target;
    /** 取球点 2 底盘中心目标（铲尖对准取球点）。 */
    private Pose2d eat2Target;

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected String programName() {
        return "FullSpline";
    }

    @Override
    protected String stateName() {
        return currentState.name();
    }

    @Override
    protected void onInit() {
        // 按红方基准坐标的取球点，换算成本方颜色后求铲尖对准的底盘中心位姿
        Pose2d cur = RobotPosition.getInstance().getPose2d();
        eat1Target = ChassisGeometry.centerPoseFromShovelFrontTarget(
                eatPoint1().getX(), eatPoint1().getY(),
                cur.position.x, cur.position.y);
        eat2Target = ChassisGeometry.centerPoseFromShovelFrontTarget(
                eatPoint2().getX(), eatPoint2().getY(),
                cur.position.x, cur.position.y);
    }

    private org.firstinspires.ftc.teamcode.utility.Vector2D eatPoint1() {
        return teamColor() == TeamColor.RED ? HypParams.EatPoint1 : HypParams.EatPoint1Blue;
    }

    private org.firstinspires.ftc.teamcode.utility.Vector2D eatPoint2() {
        return teamColor() == TeamColor.RED ? HypParams.EatPoint2 : HypParams.EatPoint2Blue;
    }

    /** 把「红方基准坐标」换算成本方颜色位姿：蓝方做原点中心对称。 */
    private Pose2d colorPose(double x, double y, double headingRad) {
        if (teamColor() == TeamColor.RED) {
            return new Pose2d(x, y, headingRad);
        }
        return new Pose2d(-x, -y, headingRad + Math.PI);
    }

    /** 样线段工厂。 */
    private static SplineMoveAction.Segment seg(Pose2d pose) {
        return SplineMoveAction.Segment.of(
                pose.position.x, pose.position.y, pose.heading.toDouble());
    }

    /** 清空动作队列并前往固定停靠位姿（只执行一次）。 */
    private void startParking(boolean clearQueue) {
        if (!routeOnly()) {
            turretBig.stop();
            turretSmall.stop();
            sweeper.setStop();
            sweeper.update();
        }
        if (clearQueue) {
            actionRunner.clear();
        }
        Pose2d guardPose = RobotPosition.getInstance().getPose2d();
        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GO_TO_STOP_POSE,
                ctxBuilder()
                        .stopPose(stopPose())
                        .stopVia(RoutineRoutes.outerLaneVia(teamColor(), guardPose, stopPose()))
                        .build()));
        parkScheduled = true;
        currentState = State.PARKING;
    }

    @Override
    protected void onParkWindow() {
        startParking(true);
    }

    @Override
    protected boolean step() {
        if (!actionRunner.isBusy()) {
            switch (currentState) {
                case START_SHOOT:
                    if (startShoot && shotsFired < startShots) {
                        if (!routeOnly()) {
                            actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.OPENING_SHOOT, ctx));
                        }
                        shotsFired = startShots;
                    }
                    currentState = State.TO_EAT_1;
                    break;

                case TO_EAT_1: {
                    List<SplineMoveAction.Segment> segs = new ArrayList<>();
                    segs.add(seg(colorPose(waypoint1X, waypoint1Y, waypoint1Heading)));
                    segs.add(seg(eat1Target));
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_SPLINE_MOVE,
                            ctxBuilder().targetPose(eat1Target).splineSegments(segs).build()));
                    currentState = State.EAT_1;
                    break;
                }

                case EAT_1:
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.EAT, ctx));
                    }
                    currentState = State.TO_SHOOT_1;
                    break;

                case TO_SHOOT_1: {
                    // 前往发射区途中升起铲子（已升起则不改变）；只跑路线时不碰集球器
                    if (!routeOnly()) {
                        sweeper.raiseShovelIfNotUp();
                    }
                    Pose2d shoot1Pose = colorPose(shoot1X, shoot1Y, shoot1Heading);
                    List<SplineMoveAction.Segment> segs = new ArrayList<>();
                    segs.add(seg(shoot1Pose));
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_SPLINE_MOVE_NO_SWEEP,
                            ctxBuilder().targetPose(shoot1Pose).splineSegments(segs).build()));
                    currentState = State.AIM_1;
                    break;
                }

                case AIM_1:
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.SHOOT_SINGLE, ctx));
                    }
                    currentState = State.TO_EAT_2;
                    break;

                case TO_EAT_2: {
                    List<SplineMoveAction.Segment> segs = new ArrayList<>();
                    segs.add(seg(colorPose(waypoint2X, waypoint2Y, waypoint2Heading)));
                    segs.add(seg(eat2Target));
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_SPLINE_MOVE,
                            ctxBuilder().targetPose(eat2Target).splineSegments(segs).build()));
                    currentState = State.EAT_2;
                    break;
                }

                case EAT_2:
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.EAT, ctx));
                    }
                    currentState = State.TO_SHOOT_2;
                    break;

                case TO_SHOOT_2: {
                    if (!routeOnly()) {
                        sweeper.raiseShovelIfNotUp();
                    }
                    Pose2d shoot2Pose = colorPose(shoot2X, shoot2Y, shoot2Heading);
                    List<SplineMoveAction.Segment> segs = new ArrayList<>();
                    segs.add(seg(shoot2Pose));
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_SPLINE_MOVE_NO_SWEEP,
                            ctxBuilder().targetPose(shoot2Pose).splineSegments(segs).build()));
                    currentState = State.AIM_2;
                    break;
                }

                case AIM_2:
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.SHOOT_SINGLE, ctx));
                    }
                    currentState = State.PARKING;
                    break;

                case PARKING:
                    // 发射动作跑完（队列空）才收炮台并停靠：与发射同帧置位 parkScheduled 会被每帧的
                    // 炮台复位覆盖掉发射指令
                    if (!parkScheduled) {
                        if (!routeOnly()) {
                            turretBig.updateManualStartPose();
                            turretSmall.updateManualStartPose();
                        }
                        startParking(false);
                    }
                    break;

                case STOP:
                default:
                    break;
            }
        }
        // 停靠完成后原地待机到比赛结束（不提前结束，保持收尾存位姿时机不变）
        return currentState == State.STOP;
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("Shots", shotsFired + "/" + startShots);
    }
}
