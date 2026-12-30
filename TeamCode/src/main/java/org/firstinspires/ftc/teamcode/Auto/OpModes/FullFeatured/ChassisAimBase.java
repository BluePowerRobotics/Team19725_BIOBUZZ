package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;

/**
 * 「底盘主动转向球门」版本的全功能吃球循环基类。
 *
 * <p>与 {@link AutoFullFeatureBase} 的唯一区别是发射动作换成
 * {@code AutoTurretAimShootWithChassisAction}——底盘先转到球门方向再发射，
 * 避免炮台超出机械转角范围。其余流程（取球点记账、自动换区、自适应停靠、禁区守卫）完全一致。
 */
@Config
public abstract class ChassisAimBase extends AutoFullFeatureBase {

    @Override
    protected String programName() {
        return "AutoChassisAim";
    }

    @Override
    protected AutoStep openingShootStep() {
        return AutoStep.CHASSIS_AIM_SHOOT;
    }

    @Override
    protected AutoStep aimShootStep() {
        return AutoStep.CHASSIS_AIM_SINGLE;
    }
}
