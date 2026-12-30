package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkPushGroundBall.PushGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队 ShootAndPark-PushGroundBall 纯路径版（4 in 采样折线正式版）：推球两段 + 停靠。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueShootAndPark-PushGroundBall PathOnly", group = "AutoPath/PathOnly")
public class AutoBlueShootAndParkMirrorYPushGroundBallPathOnly extends FixedRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "shoot-and-park push-ground-ball (blue, 4in sampled)";
    }

    @Override
    protected Pose2d startPose() {
        return PushGroundBallPathJsonData.startPoseBlue();
    }

    @Override
    protected void applyRouteDefaults() {
        // PathOnly：段末停稳，便于逐段核对（Route 层无对应开关，直接用数据类静态量）
        PushGroundBallPathJsonData.WAIT_AT_SEGMENT_END = true;
    }

    /** 两段推球 + 停靠总长约 80 in，停靠段自身较长 → 用 4.5 s 阈值。 */
    @Override
    protected long parkThresholdMs() {
        return HypParams.PARK_TIME_THRESHOLD_LONG_MS;
    }

    @Override
    protected Action buildParkPath() {
        return route(RouteKey.SP_PUSH_FULL);
    }
}
