package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「只停靠（MirrorY 起点）」：开局走 {@code PARK_SEG1}，最后 4 s 走 {@code PARK_SEG2} 进位。
 *
 * <p>行为全部在 {@link ParkOnlyMirrorYBase}，本类只声明颜色。
 */
@Config
@Autonomous(name = "AutoRedParkOnlyMirrorY", group = "Auto/Conservative")
public class AutoRedParkOnlyMirrorY extends ParkOnlyMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
