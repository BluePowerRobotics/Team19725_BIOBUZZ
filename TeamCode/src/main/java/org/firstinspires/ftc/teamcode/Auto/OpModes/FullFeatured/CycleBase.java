package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;

/**
 * 「循环路线」版全功能自动基类：把单轮吃球循环交给 {@code AutoCycleAction}。
 *
 * <p>状态机、换区判据、禁区守卫、停靠全部继承自 {@link ContinuousBase}，
 * 唯一差异是单段动作类（{@code AutoCycleAction} 替代 {@code ContinuousRouteAction}）。
 */
@Config
public abstract class CycleBase extends ContinuousBase {

    @Override
    protected String programName() {
        return "AutoCycle";
    }

    @Override
    protected AutoStep cycleStep() {
        return AutoStep.CYCLE_ROUTE;
    }
}
