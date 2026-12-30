package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「经 Hive 底部」全功能自动：行为见 {@link ViaHiveBase}。
 */
@Config
@Autonomous(name = "AutoBlueViaHive", group = "Auto/FullFeatured")
public class AutoBlueViaHive extends ViaHiveBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
