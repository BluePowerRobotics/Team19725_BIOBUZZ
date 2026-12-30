package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「规定路线 + 推球」：行为见 {@link RoutinePushGroundBallBase}。
 */
@Config
@Autonomous(name = "AutoRedRoutine-PushGroundBall", group = "Auto/Routine")
public class AutoRedRoutinePushGroundBall extends RoutinePushGroundBallBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
