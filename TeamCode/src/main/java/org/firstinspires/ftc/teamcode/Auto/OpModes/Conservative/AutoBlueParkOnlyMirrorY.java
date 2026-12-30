package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「只停靠（MirrorY 起点）」：路线由红方中心对称得到，行为见 {@link ParkOnlyMirrorYBase}。
 */
@Config
@Autonomous(name = "AutoBlueParkOnlyMirrorY", group = "Auto/Conservative")
public class AutoBlueParkOnlyMirrorY extends ParkOnlyMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
