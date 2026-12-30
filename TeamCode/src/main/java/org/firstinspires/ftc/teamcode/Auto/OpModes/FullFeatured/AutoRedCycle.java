package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「循环路线」全功能自动：行为见 {@link CycleBase}。
 */
@Config
@Autonomous(name = "AutoRedCycle", group = "Auto/FullFeatured")
public class AutoRedCycle extends CycleBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
