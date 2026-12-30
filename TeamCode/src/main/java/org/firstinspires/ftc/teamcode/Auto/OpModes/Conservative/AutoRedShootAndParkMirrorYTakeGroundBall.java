package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「发射 → 取球 → 停靠」：行为见 {@link TakeGroundBallMirrorYBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedShootAndPark-TakeGroundBall", group = "Auto/Conservative")
public class AutoRedShootAndParkMirrorYTakeGroundBall extends TakeGroundBallMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
