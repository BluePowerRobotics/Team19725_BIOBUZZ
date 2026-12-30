package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative.TakeGroundballBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 本队「规定路线 + 地面吸球（MirrorY 起点）」的 <b>PathOnly</b>：与完整版共用同一条状态机，
 * 只跳过开局发射 / 瞄准发射 / 吃球 / 放铲，并且<b>不实例化</b>集球器与炮台（{@code routeOnly()}）。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueTakeGroundballMirrorY PathOnly", group = "AutoPath/PathOnly")
public class AutoBlueTakeGroundballMirrorYPathOnly extends TakeGroundballBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected boolean routeOnly() {
        return true;
    }

    @Override
    protected boolean mirrorY() {
        return true;
    }

    @Override
    protected String programName() {
        return "routine take-groundball mirrorY (blue) [PATH ONLY]";
    }
}