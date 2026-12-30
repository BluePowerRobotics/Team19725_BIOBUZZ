package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「发射 → 连续推球 → 停靠」：行为见 {@link PushGroundBallBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedShootAndPark-PushGroundBall", group = "Auto/Conservative")
public class AutoRedShootAndParkMirrorYPushGroundBall extends PushGroundBallBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
