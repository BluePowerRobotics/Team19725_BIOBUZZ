package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「吃球循环 + HIVE 对齐 + 镜像起点」：行为见 {@link RoutineMirrorYHiveAlignBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedRoutineMirrorYHiveAlign", group = "Auto/Conservative")
public class AutoRedRoutineMirrorYHiveAlign extends RoutineMirrorYHiveAlignBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
