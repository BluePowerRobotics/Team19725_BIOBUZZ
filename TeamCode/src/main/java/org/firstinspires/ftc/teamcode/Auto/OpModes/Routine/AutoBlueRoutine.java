package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「规定路线」：路线由 {@link RoutineBase} 负责。
 *
 * <p>与红方的两处差异<b>沿用旧实现</b>（此处刻意不统一，待实机确认）：
 * <ol>
 *   <li>起点用 {@link HypParams#startPoseBlue}，而非 JSON 路径数据里的蓝方起点；</li>
 *   <li>开局发射前<b>不做</b> HIVE 换侧。</li>
 * </ol>
 */
@Config
@Autonomous(name = "AutoBlueRoutine", group = "Auto/Routine")
public class AutoBlueRoutine extends RoutineBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseBlue;
    }

    @Override
    protected boolean hiveSwapEnabled() {
        return false;
    }
}
