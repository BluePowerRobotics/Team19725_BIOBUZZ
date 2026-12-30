package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「原地发射 + 停靠（MirrorY 起点）」：路线由红方中心对称得到，行为见 {@link ShootAndParkMirrorYBase}。
 */
@Config
@Autonomous(name = "AutoBlueShootAndParkMirrorY", group = "Auto/Conservative")
public class AutoBlueShootAndParkMirrorY extends ShootAndParkMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
