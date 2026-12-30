package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「样线路径」：到达点与途经点见 {@link FullSplineBase}，行为完全在基类。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedFullSpline", group = "Auto/Conservative")
public class AutoRedFullSpline extends FullSplineBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseRed;
    }

    @Override
    protected Pose2d stopPose() {
        return HypParams.StopPoseRed;
    }

    @Override
    protected Pose2d aimGoal() {
        return HypParams.RedAudienceUp;
    }
}
