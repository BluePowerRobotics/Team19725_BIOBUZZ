package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「底盘转向 + 经 Hive 底部」全功能自动：行为见 {@link ChassisAimViaHiveBase}。
 */
@Config
@Autonomous(name = "AutoRedChassisAimViaHive", group = "Auto/FullFeatured")
public class AutoRedChassisAimViaHive extends ChassisAimViaHiveBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
