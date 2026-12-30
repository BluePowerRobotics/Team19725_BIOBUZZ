package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;

/**
 * 「两轮吃球循环 + HIVE 抬升侧对齐」家族基类。
 *
 * <p>在 {@link EatCycleBase} 基础上打开对齐：每次去发射区前用 {@code isGoalDown()} 判断 HIVE 抬升侧，
 * 与计划发射区不同侧则经 Hive 底部换到正确发射区再发射。
 */
@Config
public abstract class HiveAlignBase extends EatCycleBase {

    @Override
    protected boolean hiveAlignEnabled() {
        return true;
    }

    @Override
    protected String programName() {
        return "RoutineHiveAlign";
    }
}
