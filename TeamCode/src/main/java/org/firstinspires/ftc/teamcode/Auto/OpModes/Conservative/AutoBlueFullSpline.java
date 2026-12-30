package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「样线路径」：途经点 / 到达点由红方基准坐标做原点中心对称得到，行为见 {@link FullSplineBase}。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueFullSpline", group = "Auto/Conservative")
public class AutoBlueFullSpline extends FullSplineBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseBlue;
    }

    @Override
    protected Pose2d stopPose() {
        return HypParams.StopPoseBlue;
    }

    @Override
    protected Pose2d aimGoal() {
        return HypParams.BlueAudienceUp;
    }
}
