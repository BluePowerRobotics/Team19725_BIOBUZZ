package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「规定路线 + 地面吸球」（常规起点）：行为见 {@link TakeGroundballBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueTakeGroundball", group = "Auto/Conservative")
public class AutoBlueTakeGroundball extends TakeGroundballBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
