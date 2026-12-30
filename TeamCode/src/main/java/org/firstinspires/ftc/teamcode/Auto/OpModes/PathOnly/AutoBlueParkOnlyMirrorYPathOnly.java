package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.Route.ParkMirrorY.ParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.ParkMirrorY.ParkMirrorYRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队 ParkOnly MirrorY 纯路径版 —— 原地待机，最后 {@code PARK_TIME_THRESHOLD_MS} 沿 {@code pathParkMirrorY.pp.json} 停靠。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueParkOnlyMirrorY PathOnly", group = "AutoPath/PathOnly")
public class AutoBlueParkOnlyMirrorYPathOnly extends FixedRouteOnlyBase {

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "idle -> park mirrorY [PATH ONLY]";
    }

    @Override
    protected Pose2d startPose() {
        return ParkMirrorYPathJsonData.startPoseBlue();
    }

    @Override
    protected void applyRouteDefaults() {
        // PathOnly：段末停稳，便于逐段核对停靠路径
        ParkMirrorYRoutes.setWaitAtSegmentEnd(true);
    }

    @Override
    protected Action buildParkPath() {
        return route(RouteKey.PARK_FULL);
    }
}
