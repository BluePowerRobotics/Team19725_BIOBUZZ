package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「底盘主动转向球门」全功能自动：行为见 {@link ChassisAimBase}。
 */
@Config
@Autonomous(name = "AutoRedChassisAim", group = "Auto/FullFeatured")
public class AutoRedChassisAim extends ChassisAimBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
