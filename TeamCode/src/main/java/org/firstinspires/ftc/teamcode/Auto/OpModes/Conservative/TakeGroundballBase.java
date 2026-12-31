package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.ChassisGeometry;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 「规定路线 + 地面吸球」家族基类（Conservative 板块）。
 *
 * <h3>固定路线</h3>
 * <pre>
 *   开局原地发射 ×{@link #startShots}
 *     → 取球点 1 → 吃球 → 发射区固定点 → 单发
 *     → 取球点 2 → 吃球 → 发射区固定点 → 单发
 *     → 放铲 + 开吸球 → 吸球起始点 → 边吸边走到吸球终点
 *     → 最后 4 s 前往固定停靠位姿
 * </pre>
 *
 * <p><b>不含</b>：就近发射区选择、行驶途中三等分点改道等自动规划；取球点 / 发射区顶点 / 吸球起终点
 * 全部是固定值，由子类按颜色提供。
 *
 * <p>所有带行驶的步骤都包了盟友禁区守卫（{@code enableAllyZoneGuard}，Dashboard 可关）；
 * 发射区域选择策略（{@link #areaCycleMode}、{@link #secondCycleFirstArea}）也改为 Dashboard 参数，
 * 不再读手柄。
 */
@Config
public abstract class TakeGroundballBase extends AutoOpModeBase {

    public static final int AREA_CYCLE_MODE_OFF = 0;
    public static final int AREA_CYCLE_MODE_EVEN = 1;
    public static final int AREA_CYCLE_MODE_ODD = 2;
    public static final int AREA_CYCLE_MODE_EVERY = 3;

    /** 第二次及以后循环前往发射点时改去第一发射区域。 */
    public static boolean secondCycleFirstArea = false;
    /** 循环数驱动发射区域切换模式：0=OFF 1=EVEN 2=ODD 3=EVERY。 */
    public static int areaCycleMode = AREA_CYCLE_MODE_OFF;

    /** 规定路线状态机。 */
    private enum RoutineState {
        /** 起点原地瞄准发射 */
        START_SHOOT,
        /** 前往取球点（按 {@link #round} 选择第 1 / 2 个） */
        TO_EAT,
        /** 吃球 */
        EATING,
        /** 瞄准发射 */
        AIM,
        /** 前往发射区域固定点 */
        TO_SHOOT_2,
        /** 进入地面吸球阶段：放下铲子并开启集球器 */
        TAKE_GROUNDBALL,
        /** 前往吸球起始点 */
        TO_SWEEP_START,
        /** 边前往吸球终点边吸球 */
        SWEEPING,
        /** 前往固定停靠位姿 */
        PARKING,
        /** 结束 */
        STOP
    }

    private RoutineState currentState = RoutineState.START_SHOOT;
    private int shotsFired;
    /** 当前轮次：1 → 取球点 1，2 → 取球点 2。 */
    private int round = 1;

    // ===== 颜色 / 起点相关固定点（按颜色解析，MirrorY 只改起止位姿） =====

    /** 起点是否用 y 轴镜像版（x 取反、航向取反）。 */
    protected boolean mirrorY() {
        return false;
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

    @Override
    protected Pose2d aimGoal() {
        return teamColor() == TeamColor.RED ? HypParams.RedAudienceUp : HypParams.BlueAudienceUp;
    }

    /** 第 1 个固定取球点。 */
    protected Vector2D eatPoint1() {
        return teamColor() == TeamColor.RED ? HypParams.EatPoint1 : HypParams.EatPoint1Blue;
    }

    /** 第 2 个固定取球点。 */
    protected Vector2D eatPoint2() {
        return teamColor() == TeamColor.RED ? HypParams.EatPoint2 : HypParams.EatPoint2Blue;
    }

    /** 第一发射区域（多边形）。 */
    protected ConvexPolygon shootFirstArea() {
        return teamColor() == TeamColor.RED ? HypParams.ShootFirstAreaRed : HypParams.ShootFirstAreaBlue;
    }

    /** 第二发射区域（多边形）。 */
    protected ConvexPolygon shootSecondArea() {
        return teamColor() == TeamColor.RED ? HypParams.ShootSecondAreaRed : HypParams.ShootSecondAreaBlue;
    }

    /** 地面吸球起点。 */
    protected Pose2d sweepStart() {
        return teamColor() == TeamColor.RED ? HypParams.GroundSweepStartRed : HypParams.GroundSweepStartBlue;
    }

    /** 地面吸球终点。 */
    protected Pose2d sweepEnd() {
        return teamColor() == TeamColor.RED ? HypParams.GroundSweepEndRed : HypParams.GroundSweepEndBlue;
    }

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected String programName() {
        return mirrorY() ? "TakeGroundballMirrorY" : "TakeGroundball";
    }

    @Override
    protected String stateName() {
        return currentState.name();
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
        double heading = Math.atan2(
                aimGoal().position.y - nearest.getY(),
                aimGoal().position.x - nearest.getX());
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
    protected long parkThresholdMs() {
        return HypParams.PARK_TIME_THRESHOLD_LONG_MS;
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
                    } else {
                        currentState = RoutineState.TO_EAT;
                    }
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
                    // 中段发射走单发（不是开局爆发模式）
                    if (!routeOnly()) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.SHOOT_SINGLE, ctx));
                    }
                    if (round == 1) {
                        round = 2;
                        currentState = RoutineState.TO_EAT;
                    } else {
                        currentState = RoutineState.TAKE_GROUNDBALL;
                    }
                    break;

                case TO_SHOOT_2: {
                    // 前往发射区域途中升起铲子（已升起则不改变）；只跑路线时不碰集球器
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
                    Pose2d shootPose = toFirst
                            ? fixedShootPose(shootFirstArea())
                            : fixedShootPose(shootSecondArea());
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.PRELOAD_GUARDED_MOVE_TO_POSE,
                            ctxBuilder().targetPose(shootPose).build()));
                    currentState = RoutineState.AIM;
                    break;
                }

                case TAKE_GROUNDBALL:
                    // 放下铲子并开启集球器，为「边行驶边吸球」做准备；只跑路线时跳过
                    if (!routeOnly()) {
                        sweeper.setShovelDown();
                        sweeper.setEat();
                        sweeper.update();
                    }
                    currentState = RoutineState.TO_SWEEP_START;
                    break;

                case TO_SWEEP_START:
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_MOVE_TO_POSE_NO_SWEEP,
                            ctxBuilder().targetPose(sweepStart()).build()));
                    currentState = RoutineState.SWEEPING;
                    break;

                case SWEEPING:
                    // 只跑路线时不能走 GUARDED_SWEEP（其 SweepMoveAction 需要集球器），
                    // 退化为与旧 PathOnly 相同的纯行驶段
                    actionRunner.add(AutoActionDispatcher.action(board(),
                            routeOnly() ? AutoStep.GUARDED_MOVE_TO_POSE_NO_SWEEP : AutoStep.GUARDED_SWEEP,
                            ctxBuilder().targetPose(sweepEnd()).build()));
                    currentState = RoutineState.PARKING;
                    break;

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
        telemetry.addData("2ndCycleFirstArea", secondCycleFirstArea);
    }
}
