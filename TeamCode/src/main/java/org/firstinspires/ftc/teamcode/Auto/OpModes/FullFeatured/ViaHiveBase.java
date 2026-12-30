package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;

/**
 * 「从 Hive 底部穿过」版本的全功能吃球循环基类。
 *
 * <p>状态机与 {@link AutoFullFeatureBase} 完全一致（发射仍用 {@code AutoAimAction} 自动瞄准），
 * 只把两段行驶改为穿 Hive 底部：
 * <ul>
 *   <li>前往取球点：{@code GoToUnvisitedEatPointViaHiveAction}；</li>
 *   <li>前往发射区：{@code GoToShootAreaAction(throughHive = true)}。</li>
 * </ul>
 *
 * <p>与 {@link ChassisAimViaHiveBase} 的区别：本族发射时<b>不让底盘转向</b>球门。
 */
@Config
public abstract class ViaHiveBase extends AutoFullFeatureBase {

    @Override
    protected String programName() {
        return "AutoViaHive";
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
