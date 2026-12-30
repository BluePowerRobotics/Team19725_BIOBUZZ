package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePushGroundBall.Routine_PushGroundBall_PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队「规定路线 + 推球」PathOnly：只跑推球族的五段固定路线。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedRoutine-PushGroundBall PathOnly", group = "AutoPath/PathOnly")
public class AutoRedRoutinePushGroundBallPathOnly extends RoutineRouteOnlyBase {

    /** 本程序专属的盟友活动区（禁区）守卫开关。 */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected String programName() {
        return "routine push-ground-ball [PATH ONLY]";
    }

    @Override
    protected Pose2d startPose() {
        return Routine_PushGroundBall_PathJsonData.startPose();
    }

    @Override
    protected boolean enableAllyZoneGuard() {
        return ENABLE_ALLY_ZONE_GUARD;
    }

    @Override
    protected void applyRouteDefaults() {
        Routine_PushGroundBall_PathJsonData.WAIT_AT_SEGMENT_END = true;
    }

    @Override
    protected RouteKey toSecondShootKey() {
        // 旧程序用切线版（buildPathToSecondShootTangential）
        return RouteKey.ROUTINE_PUSH_TO_SECOND_SHOOT_TANGENTIAL;
    }

    @Override
    protected RouteKey toFirstShootKey() {
        return RouteKey.ROUTINE_PUSH_3_TO_FIRST;
    }

    @Override
    protected RouteKey backToSecondKey() {
        return RouteKey.ROUTINE_PUSH_3_BACK_TO_SECOND;
    }

    @Override
    protected RouteKey continueKey() {
        return RouteKey.ROUTINE_PUSH_CONTINUE;
    }

    @Override
    protected RouteKey parkingKey() {
        return RouteKey.ROUTINE_PUSH_PARKING_SMART;
    }
}
