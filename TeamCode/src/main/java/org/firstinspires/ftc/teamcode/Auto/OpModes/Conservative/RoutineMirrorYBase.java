package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;

/**
 * 「两轮吃球循环（y 轴镜像起点）」家族基类：行为与 {@link EatCycleBase} 完全一致，
 * 只是起止位姿换成镜像版（红方 {@code startPoseRedMirrorY} / {@code StopPoseRedMirrorY}）。
 */
@Config
public abstract class RoutineMirrorYBase extends EatCycleBase {

    @Override
    protected boolean mirrorY() {
        return true;
    }

    @Override
    protected String programName() {
        return "RoutineMirrorY";
    }
}
