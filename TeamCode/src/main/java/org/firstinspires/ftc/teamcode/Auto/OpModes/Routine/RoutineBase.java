package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.HiveSideSwap;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineMainRoutes;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 「规定路线」家族基类（Routine 板块，{@code path1.pp.json} + {@code path3new.pp.json}）。
 *
 * <pre>
 *   开局原地爆发发射 ×{@link #startShots}（先用 {@code ROUTINE_START} 固定参数确认 HIVE 抬升侧）
 *     → ROUTINE_TO_SECOND_SHOOT 到第二发射点
 *       ├─ HIVE 处于抬升侧（AUDIENCE_UP / AUDIENCE_DOWN）→ 原地单发（SECOND_SHOOT）→ ROUTINE_CONTINUE
 *       └─ 非抬升侧 → ROUTINE_3_TO_FIRST 去第一发射点 → 单发（FIRST_SHOOT）
 *                     → ROUTINE_3_BACK_TO_SECOND 原路返回 → ROUTINE_CONTINUE
 *     → ROUTINE_PARKING_SMART 停靠（最后 4 s 兜底，若还没走到停靠段）
 * </pre>
 *
 * <p>段末不停顿由 {@link RoutineMainRoutes#applyProgramDefaults()} 统一设置（{@link #onInit()} 里调用）。
 * 全程带盟友禁区守卫（{@code GUARDED_ROUTE}），可用 {@code enableAllyZoneGuard} 关闭。
 */
@Config
public abstract class RoutineBase extends AutoOpModeBase {

    /** 状态机。 */
    protected enum State {
        /** 起点原地发射 */
        START_SHOOT,
        /** 到第二发射点 */
        PATH_TO_SHOOT_2,
        /** 第二发射点原地发射 */
        AIM_SHOOT_2,
        /** 去第一发射点 */
        PATH_TO_SHOOT_1,
        /** 第一发射点原地发射 */
        AIM_SHOOT_1,
        /** 原路返回第二发射点 */
        PATH_BACK,
        /** 继续走后半段 */
        PATH_CONTINUE,
        /** 停靠 */
        PARKING,
        /** 结束 */
        STOP
    }

    private State currentState = State.START_SHOOT;
    private int shotsFired;
    /** 是否已做过一次 HIVE 换侧（只换一次，避免来回换）。 */
    private boolean hiveSwapped;

    @Override
    protected AutoBoard board() {
        return AutoBoard.ROUTINE;
    }

    @Override
    protected String programName() {
        return "Routine";
    }

    @Override
    protected String stateName() {
        return currentState.name();
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutes.startPose(RouteKey.ROUTINE_TO_SECOND_SHOOT, teamColor());
    }

    /** 本族只用固定发射点，不按瞄准目标选点；此值仅用于填充运行上下文。 */    @Override
    protected Pose2d aimGoal() {
        return teamColor() == TeamColor.RED ? HypParams.RedAudienceUp : HypParams.BlueAudienceUp;
    }

    /** 停靠由 {@code ROUTINE_PARKING_SMART} 路线负责，此值仅用于填充运行上下文。 */
    @Override
    protected Pose2d stopPose() {
        return teamColor() == TeamColor.RED ? HypParams.StopPoseRed : HypParams.StopPoseBlue;
    }

    /** 开局发射前是否做 HIVE 换侧（蓝方旧实现不做）。 */
    protected boolean hiveSwapEnabled() {
        return true;
    }

    @Override
    protected void onInit() {
        // 段末不停顿：每段终点直接接下一个 Action
        RoutineMainRoutes.applyProgramDefaults();
    }

    private org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext routeCtx(RouteKey key) {
        return ctxBuilder().routeKey(key).build();
    }

    // ===== 路线键与动作钩子：推球版只换键、换「去第二发射点」那一段 =====

    /** 去第二发射点（推球版覆写为「推球两段 + 并行抬铲」）。 */
    protected void enqueueToSecondShoot() {
        sweeper.raiseShovelIfNotUp();
        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_ROUTE,
                routeCtx(RouteKey.ROUTINE_TO_SECOND_SHOOT)));
    }

    /** 去第一发射点的路线。 */
    protected RouteKey key3ToFirst() {
        return RouteKey.ROUTINE_3_TO_FIRST;
    }

    /** 原路返回第二发射点的路线。 */
    protected RouteKey key3BackToSecond() {
        return RouteKey.ROUTINE_3_BACK_TO_SECOND;
    }

    /** 后半段继续走的路线。 */
    protected RouteKey keyContinue() {
        return RouteKey.ROUTINE_CONTINUE;
    }

    /** 停靠路线。 */
    protected RouteKey keyParkingSmart() {
        return RouteKey.ROUTINE_PARKING_SMART;
    }

    /** 清空动作队列并沿固定路线的停靠段停靠（只执行一次）。 */
    private void startParking() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(AutoRoutes.route(keyParkingSmart(), teamColor()));
        parkScheduled = true;
        currentState = State.PARKING;
    }

    @Override
    protected void onParkWindow() {
        startParking();
    }

    @Override
    protected boolean step() {
        if (!actionRunner.isBusy()) {
            // 发射前 HIVE 抬升侧判定（每帧取值；换侧只做一次）
            boolean hiveLifted = HiveSideSwap.isHiveLifted();
            switch (currentState) {
                case START_SHOOT:
                    if (startShoot && shotsFired < startShots && hiveSwapEnabled() && !hiveLifted && !hiveSwapped) {
                        // 不在 HIVE 抬升侧 → 沿线换侧到另一发射点后重试
                        hiveSwapped = true;
                        actionRunner.add(HiveSideSwap.buildSwapAction(teamColor(), drive,
                                RobotPosition.getInstance().getPose2d()));
                        break;
                    }
                    if (startShoot && shotsFired < startShots) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.OPENING_SHOOT,
                                ctxBuilder().shootPoint(FixedShootAction.JsonPoint.ROUTINE_START).build()));
                        shotsFired = startShots;
                    }
                    currentState = State.PATH_TO_SHOOT_2;
                    break;

                case PATH_TO_SHOOT_2:
                    enqueueToSecondShoot();
                    currentState = State.AIM_SHOOT_2;
                    break;

                case AIM_SHOOT_2: {
                    // HIVE 抬升侧：AUDIENCE_UP / AUDIENCE_DOWN 任一
                    boolean liftedSide = HiveSideSwap.isHiveLifted();
                    if (liftedSide) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.SHOOT_SINGLE,
                                ctxBuilder().shootPoint(FixedShootAction.JsonPoint.SECOND_SHOOT).build()));
                        currentState = State.PATH_CONTINUE;
                    } else {
                        currentState = State.PATH_TO_SHOOT_1;
                    }
                    break;
                }

                case PATH_TO_SHOOT_1:
                    sweeper.raiseShovelIfNotUp();
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_ROUTE,
                            routeCtx(key3ToFirst())));
                    currentState = State.AIM_SHOOT_1;
                    break;

                case AIM_SHOOT_1:
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.SHOOT_SINGLE,
                            ctxBuilder().shootPoint(FixedShootAction.JsonPoint.FIRST_SHOOT).build()));
                    currentState = State.PATH_BACK;
                    break;

                case PATH_BACK:
                    sweeper.raiseShovelIfNotUp();
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_ROUTE,
                            routeCtx(key3BackToSecond())));
                    currentState = State.PATH_CONTINUE;
                    break;

                case PATH_CONTINUE:
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GUARDED_ROUTE,
                            routeCtx(keyContinue())));
                    currentState = State.PARKING;
                    break;

                case PARKING:
                    if (!parkScheduled) {
                        startParking();
                    } else {
                        currentState = State.STOP;
                    }
                    break;

                case STOP:
                default:
                    break;
            }
        }
        return currentState == State.STOP;
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("Shots", shotsFired + "/" + startShots);
        telemetry.addData("HiveState", RobotPosition.getInstance().getHiveState());
    }
}
