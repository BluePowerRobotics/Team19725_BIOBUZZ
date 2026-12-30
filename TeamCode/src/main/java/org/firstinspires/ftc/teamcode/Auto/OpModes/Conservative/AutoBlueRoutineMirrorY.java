package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「吃球循环（y 轴镜像起点）」：行为见 {@link RoutineMirrorYBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueRoutineMirrorY", group = "Auto/Conservative")
public class AutoBlueRoutineMirrorY extends RoutineMirrorYBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
