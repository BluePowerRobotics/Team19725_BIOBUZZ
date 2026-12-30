package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「原地发射 + 停靠（MirrorY 起点）」：行为全部在 {@link ShootAndParkMirrorYBase}，本类只声明颜色。
 */
@Config
@Autonomous(name = "AutoRedShootAndParkMirrorY", group = "Auto/Conservative")
public class AutoRedShootAndParkMirrorY extends ShootAndParkMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
