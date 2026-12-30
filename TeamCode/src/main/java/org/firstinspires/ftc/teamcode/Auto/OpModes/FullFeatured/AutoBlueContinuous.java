package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「连续路线」全功能自动：行为见 {@link ContinuousBase}。
 */
@Config
@Autonomous(name = "AutoBlueContinuous", group = "Auto/FullFeatured")
public class AutoBlueContinuous extends ContinuousBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
