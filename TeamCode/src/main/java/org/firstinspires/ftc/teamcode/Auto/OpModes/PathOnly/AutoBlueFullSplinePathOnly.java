package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative.FullSplineBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队「样线路径」的 <b>PathOnly</b>：与完整版共用同一条状态机，
 * 只跳过开局发射 / 瞄准发射 / 吃球 / 放铲，并且<b>不实例化</b>集球器与炮台（{@code routeOnly()}）。
 *
 * <p>样线途经点与到达点沿用 {@link FullSplineBase} 的 Dashboard 参数（红方坐标为基准、蓝方中心对称）。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueFullSpline PathOnly", group = "AutoPath/PathOnly")
public class AutoBlueFullSplinePathOnly extends FullSplineBase {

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

    @Override
    protected boolean routeOnly() {
        return true;
    }

    @Override
    protected String programName() {
        return "full-spline (blue) [PATH ONLY]";
    }
}
