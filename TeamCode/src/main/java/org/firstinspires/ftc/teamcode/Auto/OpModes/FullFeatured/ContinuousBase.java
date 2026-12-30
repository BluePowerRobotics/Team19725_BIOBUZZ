package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 「连续路线」版全功能自动基类：整轮吃球循环压成一个 {@code ContinuousRouteAction}。
 *
 * <h3>与 {@link AutoFullFeatureBase} 的区别</h3>
 * <ul>
 *   <li>没有 {@code TO_EAT_POINT / EATING / TO_SHOOT_AREA / AIM_SHOOT} 四个中间状态——
 *       一条轨迹内完成「取球 → 吃球 → 移动到发射区 → 瞄准 → 发射」；</li>
 *   <li>没有循环上限，跑到比赛结束前最后一次停靠窗口为止；</li>
 *   <li>换区判定用 {@code cycleCount}（从 0 开始，首个 <b>循环</b> 视为第 0 轮），
 *       而 {@link AutoFullFeatureBase} 用 {@code cyclesDone + 1}。</li>
 * </ul>
 */
@Config
public abstract class ContinuousBase extends AutoFullFeatureBase {

    /** 已投递的连续路线段数（0 表示尚未开始第一段）。 */
    protected int cycleCount;

    @Override
    protected String programName() {
        return "AutoContinuous";
    }

    /** 单段循环所用的步骤（`Cycle` 族覆写为 {@link AutoStep#CYCLE_ROUTE}）。 */
    protected AutoStep cycleStep() {
        return AutoStep.CONTINUOUS_ROUTE;
    }

    @Override
    protected void onStart() {
        super.onStart();
        // 开局爆发发射（Dashboard 可关闭）
        if (startShoot) {
            actionRunner.add(AutoActionDispatcher.action(board(), openingShootStep(), ctx));
        }
        // 首个周期：不指定发射区（ContinuousRouteAction 内部按当前位姿自动选）
        actionRunner.add(AutoActionDispatcher.action(board(), cycleStep(), ctx));
        cycleCount++;
        // 之后每段路线结束都回到 CYCLE 投递下一段（本族没有取球/发射中间状态）
        currentState = AutoState.CYCLE;
    }

    @Override
    protected boolean step() {
        if (!actionRunner.isBusy() && !updateZoneGuard()) {
            switch (currentState) {
                case CYCLE:
                    actionRunner.add(AutoActionDispatcher.action(board(), cycleStep(), nextCycleCtx()));
                    cycleCount++;
                    break;

                case PARKING:
                    sweeper.raiseShovelIfNotUp();
                    turretBig.updateManualStartPose();
                    turretSmall.updateManualStartPose();
                    currentState = AutoState.STOP;
                    break;

                default:
                    break;
            }
        }
        return currentState == AutoState.STOP;
    }

    /** 按换区策略计算下一段的发射区，并生成运行上下文。 */
    private AutoContext nextCycleCtx() {
        boolean toFirst = false;
        int mode = areaCycleMode;
        if (mode != AREA_CYCLE_MODE_OFF) {
            boolean isEven = cycleCount % 2 == 0;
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
        } else if (cycleCount >= 2 && secondCycleFirstArea) {
            toFirst = true;
        }
        int targetArea = toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
        Pose2d goal = RobotPosition.getInstance().getGoalPose();
        return ctxBuilder().areaIndex(targetArea).goal(goal).build();
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("Cycles", cycleCount);
        telemetry.addData("Escaping", zoneEscapeActive);
    }
}
