package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「底盘主动转向球门」全功能自动：行为见 {@link ChassisAimBase}。
 */
@Config
@Autonomous(name = "AutoBlueChassisAim", group = "Auto/FullFeatured")
public class AutoBlueChassisAim extends ChassisAimBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
