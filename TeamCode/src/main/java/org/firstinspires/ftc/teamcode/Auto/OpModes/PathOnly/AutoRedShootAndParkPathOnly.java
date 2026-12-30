package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 红队极简自动 PathOnly —— 原地待机 + 最后 {@code PARK_TIME_THRESHOLD_MS} 停靠（跳过发射）。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedShootAndPark PathOnly", group = "AutoPath/PathOnly")
public class AutoRedShootAndParkPathOnly extends FixedRouteOnlyBase {

    /** 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，可用 Dashboard 单独开关。 */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected String programName() {
        return "idle -> park [PATH ONLY - shoot skipped]";
    }

    @Override
    protected Pose2d startPose() {
        return HypParams.startPoseRed;
    }

    @Override
    protected boolean enableAllyZoneGuard() {
        return ENABLE_ALLY_ZONE_GUARD;
    }

    @Override
    protected Action buildParkPath() {
        // TODO(Route): 未找到等价 RouteKey（停靠由 GoToStopPose 运行时规划），暂沿用旧调用
        Pose2d stop = HypParams.StopPoseRed;
        MecanumDrive drive = RobotPosition.getInstance().getDrive();
        return new GoToStopPose(teamColor(), drive, stop,
                RoutineRoutes.outerLaneVia(teamColor(), RobotPosition.getInstance().getPose2d(), stop));
    }
}
