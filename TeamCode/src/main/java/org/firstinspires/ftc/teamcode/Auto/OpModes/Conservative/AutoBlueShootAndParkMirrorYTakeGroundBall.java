package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「发射 → 取球 → 停靠」：路线由红方中心对称得到，行为见 {@link TakeGroundBallMirrorYBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueShootAndPark-TakeGroundBall", group = "Auto/Conservative")
public class AutoBlueShootAndParkMirrorYTakeGroundBall extends TakeGroundBallMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
