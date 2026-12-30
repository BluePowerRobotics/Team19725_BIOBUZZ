package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「规定路线 + 推球」：路线由红方中心对称得到，行为见 {@link RoutinePushGroundBallBase}。
 */
@Config
@Autonomous(name = "AutoBlueRoutine-PushGroundBall", group = "Auto/Routine")
public class AutoBlueRoutinePushGroundBall extends RoutinePushGroundBallBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
