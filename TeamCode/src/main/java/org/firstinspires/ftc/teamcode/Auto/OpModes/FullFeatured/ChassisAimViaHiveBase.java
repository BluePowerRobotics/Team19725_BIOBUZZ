package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;

/**
 * 「底盘主动转向球门 + 从 Hive 底部穿过」版本的全功能吃球循环基类。
 *
 * <p>在 {@link ChassisAimBase} 基础上把两段行驶改为穿过 Hive 底部：
 * <ul>
 *   <li>前往取球点：{@code GoToUnvisitedEatPointViaHiveAction}；</li>
 *   <li>前往发射区：{@code GoToShootAreaAction(throughHive = true)}。</li>
 * </ul>
 */
@Config
public abstract class ChassisAimViaHiveBase extends ChassisAimBase {

    @Override
    protected String programName() {
        return "AutoChassisAimViaHive";
    }

    @Override
    protected AutoStep eatPointStep() {
        return AutoStep.GO_TO_UNVISITED_EAT_POINT_VIA_HIVE;
    }

    @Override
    protected boolean throughHiveWhenGoingToShootArea() {
        return true;
    }
}
