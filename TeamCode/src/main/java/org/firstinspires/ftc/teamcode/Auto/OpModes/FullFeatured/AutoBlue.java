package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队全功能自动（吃球循环 + 自动瞄准 + 自动换区）：行为见 {@link AutoFullFeatureBase}。
 */
@Config
@Autonomous(name = "AutoBlue", group = "Auto/FullFeatured")
public class AutoBlue extends AutoFullFeatureBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
