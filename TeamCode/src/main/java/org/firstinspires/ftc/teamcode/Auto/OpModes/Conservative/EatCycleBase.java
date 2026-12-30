package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.HiveRouteAction;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 「两轮吃球循环」家族基类：开局发射 → 取球点 1 → 吃 → 发射区 → 单发 →
 * 取球点 2 → 吃 → 发射区 → 单发 → 停靠。
 *
 * <p>两个可选开关由子类决定，组合出 4 个程序：
 * <ul>
 *   <li>{@link #hiveAlignEnabled()}：去发射区前是否做 HIVE 抬升侧对齐（不同侧则经 Hive 底部换区）；</li>
 *   <li>{@link #mirrorY()}：起止位姿是否用 y 轴镜像版。</li>
 * </ul>
 *
 * <p>板块为 {@link AutoBoard#CONSERVATIVE}：本族用吃球 + 就近发射区 + 禁区守卫这套 Action，
 * 与固定路线的 {@code RoutineBase}（{@code GUARDED_ROUTE}）不是同一套。
 */
@Config
public abstract class EatCycleBase extends AutoOpModeBase {

    public static final int AREA_CYCLE_MODE_OFF = 0;
    public static final int AREA_CYCLE_MODE_EVEN = 1;
    public static final int AREA_CYCLE_MODE_ODD = 2;
    public static final int AREA_CYCLE_MODE_EVERY = 3;

    /** 第二次及以后循环前往发射点时改去第一发射区域。 */
    public static boolean secondCycleFirstArea = false;
    /** 循环数驱动发射区域切换模式：0=OFF 1=EVEN 2=ODD 3=EVERY。 */
    public static int areaCycleMode = AREA_CYCLE_MODE_OFF;

    private enum RoutineState { START_SHOOT, TO_EAT, EATING, AIM, TO_SHOOT_2, PARKING, STOP }

    private RoutineState currentState = RoutineState.START_SHOOT;
    private int shotsFired;
    /** 当前轮次：1 → 取球点 1，2 → 取球点 2。 */
    private int round = 1;

    // ===== 子类开关 =====

    /** 去发射区前是否做 HIVE 抬升侧对齐。 */
    protected boolean hiveAlignEnabled() {
        return false;
    }

    /** 起止位姿是否用 y 轴镜像版。 */
    protected boolean mirrorY() {
        return false;
    }

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected Pose2d startPose() {
        boolean red = teamColor() == TeamColor.RED;
        if (red) {
            return mirrorY() ? HypParams.startPoseRedMirrorY : HypParams.startPoseRed;
        }
        return mirrorY() ? HypParams.startPoseBlueMirrorY : HypParams.startPoseBlue;
    }

    @Override
    protected Pose2d stopPose() {
        boolean red = teamColor() == TeamColor.RED;
        if (red) {
            return mirrorY() ? HypParams.StopPoseRedMirrorY : HypParams.StopPoseRed;
        }
        return mirrorY() ? HypParams.StopPoseBlueMirrorY : HypParams.StopPoseBlue;
    }

    /** 固定预瞄球门（旧实现：始终瞄准本方抬升侧上方球门，与 HIVE 抬升状态无关）。 */
    @Override
    protected Pose2d aimGoal() {
        return audienceUp();
    }

    @Override
    protected String stateName() {
        return currentState.name();
    }

    /** 本方抬升侧球门。 */
    protected Pose2d audienceUp() {
        return teamColor() == TeamColor.RED ? HypParams.RedAudienceUp : HypParams.BlueAudienceUp;
    }

    /** 本方另一侧球门。 */
    protected Pose2d audienceDown() {
        return teamColor() == TeamColor.RED ? HypParams.RedAudienceDown : HypParams.BlueAudienceDown;
    }

    /** 取球点 1（本方颜色）。 */
    protected Vector2D eatPoint1() {
        return teamColor() == TeamColor.RED ? HypParams.EatPoint1 : HypParams.EatPoint1Blue;
    }

    /** 取球点 2（本方颜色）。 */
    protected Vector2D eatPoint2() {
        return teamColor() == TeamColor.RED ? HypParams.EatPoint2 : HypParams.EatPoint2Blue;
    }

    /** 第一发射区域。 */
    protected ConvexPolygon shootFirstArea() {
        return teamColor() == TeamColor.RED ? HypParams.ShootFirstAreaRed : HypParams.ShootFirstAreaBlue;
    }

    /** 第二发射区域。 */
    protected ConvexPolygon shootSecondArea() {
        return teamColor() == TeamColor.RED ? HypParams.ShootSecondAreaRed : HypParams.ShootSecondAreaBlue;
    }

    /**
     * HIVE 抬升侧对应的正确发射区序号：
     * 红队 {@code goalDown=false → FIRST}、{@code true → SECOND}；蓝队中心对称相反。
     */
    private int correctAreaIndex(boolean goalDown) {
        if (teamColor() == TeamColor.RED) {
            return goalDown ? HiveRouteAction.SECOND : HiveRouteAction.FIRST;
        }
        return goalDown ? HiveRouteAction.FIRST : HiveRouteAction.SECOND;
    }

    /** 固定取球位姿：铲尖落在指定取球点，车头朝该点。 */
    private Pose2d fixedEatPose(Vector2D eatPoint) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        return ChassisGeometry.centerPoseFromShovelFrontTarget(
                eatPoint.getX(), eatPoint.getY(),
                current.position.x, current.position.y);
    }

    /** 固定发射位姿：取区域中距场地原点最近的顶点，车头预瞄固定球门。 */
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
        Pose2d goal = audienceUp();
        double heading = Math.atan2(
                goal.position.y - nearest.getY(), goal.position.x - nearest.getX());
        return new Pose2d(nearest.getX(), nearest.getY(), heading);
    }

    /** 清空动作队列并前往固定停靠位姿（只执行一次）。 */
    private void startParking() {
        if (!routeOnly()) {
            turretBig.stop();
            turretSmall.stop();
            sweeper.setStop();
            sweeper.update();
        }
        actionRunner.clear();
        Pose2d guardPose = RobotPosition.getInstance().getPose2d();
        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GO_TO_STOP_POSE,
                ctxBuilder()
                        .stopPose(stopPose())
                        .stopVia(RoutineRoutes.outerLaneVia(teamColor(), guardPose, stopPose()))
                        .build()));
        parkScheduled = true;
        currentState = RoutineState.PARKING;
    }

    @Override
    protected void onParkWindow() {
        startParking();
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
                    round = 1;
                    currentState = RoutineState.TO_EAT;
                    break;

                case TO_EAT: {
                    Pose2d eatPose = fixedEatPose(round == 1 ? eatPoint1() : eatPoint2());
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_MOVE_TO_POSE,
                            ctxBuilder().targetPose(eatPose).build()));
                    currentState = RoutineState.EATING;
                    break;
                }

                case EATING:
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.EAT, ctx));
                    }
                    currentState = RoutineState.TO_SHOOT_2;
                    break;

                case AIM:
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.SHOOT_SINGLE, ctx));
                    }
                    if (round == 1) {
                        round = 2;
                        currentState = RoutineState.TO_EAT;
                    } else {
                        currentState = RoutineState.PARKING;
                    }
                    break;

                case TO_SHOOT_2: {
                    // 前往发射区途中抬铲（已抬起则不改变）；只跑路线时不碰集球器
                    if (!routeOnly()) {
                        sweeper.raiseShovelIfNotUp();
                    }

                    boolean toFirst = false;
                    int mode = areaCycleMode;
                    if (mode != AREA_CYCLE_MODE_OFF) {
                        boolean isEven = round % 2 == 0;
                        switch (mode) {
                            case AREA_CYCLE_MODE_EVEN:
                                toFirst = isEven;
                                break;
                            case AREA_CYCLE_MODE_ODD:
                                toFirst = !isEven;
                                break;
                            case AREA_CYCLE_MODE_EVERY:
                                toFirst = isEven;
                                break;
                            default:
                                break;
                        }
                    } else if (round >= 2 && secondCycleFirstArea) {
                        toFirst = true;
                    }

                    ConvexPolygon plannedArea = toFirst ? shootFirstArea() : shootSecondArea();
                    boolean needReRoute = false;
                    Pose2d hiveAlignedGoal = audienceUp();
                    int correctAreaIndex = 0;
                    if (hiveAlignEnabled()) {
                        // ===== HIVE 抬升侧对齐 =====
                        int plannedAreaIndex = toFirst ? HiveRouteAction.FIRST : HiveRouteAction.SECOND;
                        boolean goalDown = RobotPosition.getInstance().isGoalDown();
                        correctAreaIndex = correctAreaIndex(goalDown);
                        hiveAlignedGoal = goalDown ? audienceDown() : audienceUp();
                        needReRoute = plannedAreaIndex != correctAreaIndex;
                    }

                    if (!needReRoute) {
                        // 同侧（或未启用对齐）：轻装前往计划发射区并预载炮台
                        Pose2d shootPose = fixedShootPose(plannedArea);
                        actionRunner.add(AutoActionDispatcher.action(board(),
                                AutoStep.PRELOAD_GUARDED_MOVE_TO_POSE,
                                ctxBuilder().targetPose(shootPose).build()));
                    } else {
                        // 不同侧：经 Hive 底部前往抬升侧对应的正确发射区（瞄准抬升侧球门）
                        actionRunner.add(AutoActionDispatcher.action(board(),
                                AutoStep.GUARDED_GO_TO_SHOOT_AREA_VIA_HIVE,
                                ctxBuilder().areaIndex(correctAreaIndex).goal(hiveAlignedGoal).build()));
                    }
                    currentState = RoutineState.AIM;
                    break;
                }

                case PARKING:
                    if (!routeOnly()) {
                        turretBig.updateManualStartPose();
                        turretSmall.updateManualStartPose();
                    }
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
        return currentState == RoutineState.STOP;
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("Round", round);
        telemetry.addData("Shots", shotsFired + "/" + startShots);
        telemetry.addData("AreaCycleMode", areaCycleMode);
        if (hiveAlignEnabled()) {
            telemetry.addData("goalDown(HiveAlign)", RobotPosition.getInstance().isGoalDown());
        }
    }
}
