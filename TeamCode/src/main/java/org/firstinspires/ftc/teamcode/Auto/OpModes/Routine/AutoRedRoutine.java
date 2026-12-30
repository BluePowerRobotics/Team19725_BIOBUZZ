package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「规定路线」：路线由 {@link RoutineBase} 负责；红方开局会先确认 HIVE 抬升侧。
 */
@Config
@Autonomous(name = "AutoRedRoutine", group = "Auto/Routine")
public class AutoRedRoutine extends RoutineBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }
}
