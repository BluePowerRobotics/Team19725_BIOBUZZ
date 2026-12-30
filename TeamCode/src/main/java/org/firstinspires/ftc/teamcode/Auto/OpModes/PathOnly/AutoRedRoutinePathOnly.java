package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.Routine.AutoRoutine_PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 红队规定路线 PathOnly：只跑固定路线的五段（不含瞄准 / 发射 / 吃球）。
 */
@Disabled
@Config
@Autonomous(name = "AutoRedRoutine PathOnly", group = "AutoPath/PathOnly")
public class AutoRedRoutinePathOnly extends RoutineRouteOnlyBase {

    /** 本程序专属的盟友活动区（禁区）守卫开关。 */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    @Override
    protected TeamColor teamColor() {
        return TeamColor.RED;
    }

    @Override
    protected String programName() {
        return "path1.pp.json [PATH ONLY]";
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutine_PathJsonData.startPose();
    }

    @Override
    protected boolean enableAllyZoneGuard() {
        return ENABLE_ALLY_ZONE_GUARD;
    }

    @Override
    protected void applyRouteDefaults() {
        // PathOnly：段末停稳，便于逐段核对（Route 层只提供「段末不停稳」的默认值，故直接用数据类静态量）
        AutoRoutine_PathJsonData.WAIT_AT_SEGMENT_END = true;
    }

    @Override
    protected RouteKey toSecondShootKey() {
        return RouteKey.ROUTINE_TO_SECOND_SHOOT;
    }

    @Override
    protected RouteKey toFirstShootKey() {
        return RouteKey.ROUTINE_3_TO_FIRST;
    }

    @Override
    protected RouteKey backToSecondKey() {
        return RouteKey.ROUTINE_3_BACK_TO_SECOND;
    }

    @Override
    protected RouteKey continueKey() {
        return RouteKey.ROUTINE_CONTINUE;
    }

    @Override
    protected RouteKey parkingKey() {
        return RouteKey.ROUTINE_PARKING_SMART;
    }
}
