package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「吃球循环 + HIVE 对齐 + 镜像起点」：抬升侧判定按中心对称相反，行为见 {@link RoutineMirrorYHiveAlignBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueRoutineMirrorYHiveAlign", group = "Auto/Conservative")
public class AutoBlueRoutineMirrorYHiveAlign extends RoutineMirrorYHiveAlignBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }
}
