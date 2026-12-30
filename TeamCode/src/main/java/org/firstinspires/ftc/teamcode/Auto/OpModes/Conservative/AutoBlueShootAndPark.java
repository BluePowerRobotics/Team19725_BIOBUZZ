package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「原地发射 + 待机 + 最后 4 s 停靠」（非 MirrorY 起点）：行为见 {@link ShootAndParkBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueShootAndPark", group = "Auto/Conservative")
public class AutoBlueShootAndPark extends ShootAndParkBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
