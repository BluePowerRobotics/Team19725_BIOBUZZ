package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「底盘转向 + 经 Hive 底部」全功能自动：行为见 {@link ChassisAimViaHiveBase}。
 */
@Config
@Autonomous(name = "AutoBlueChassisAimViaHive", group = "Auto/FullFeatured")
public class AutoBlueChassisAimViaHive extends ChassisAimViaHiveBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
