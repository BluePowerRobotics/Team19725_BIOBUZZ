package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkMirrorY.ShootAndParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkMirrorY.ShootAndParkMirrorYRoutes;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 蓝队极简自动 PathOnly —— MirrorY 起点，原地待机 + 最后 {@code PARK_TIME_THRESHOLD_MS} 停靠（不发射）。
 */
@Disabled
@Config
@Autonomous(name = "AutoBlueShootAndParkMirrorY PathOnly", group = "AutoPath/PathOnly")
public class AutoBlueShootAndParkMirrorYPathOnly extends FixedRouteOnlyBase {

    /** 本程序专属的盟友活动区（禁区）守卫开关：只影响本程序，可用 Dashboard 单独开关。 */
    public static boolean ENABLE_ALLY_ZONE_GUARD = false;

    @Override
    protected TeamColor teamColor() {
        return TeamColor.BLUE;
    }

    @Override
    protected String programName() {
        return "idle -> park [PATH ONLY - shoot skipped]";
    }

    @Override
    protected Pose2d startPose() {
        return ShootAndParkMirrorYPathJsonData.startPoseBlue();
    }

    @Override
    protected boolean enableAllyZoneGuard() {
        return ENABLE_ALLY_ZONE_GUARD;
    }

    @Override
    protected void applyRouteDefaults() {
        // 比赛程序行为：段末不停稳，直接停靠收尾
        ShootAndParkMirrorYRoutes.setWaitAtSegmentEnd(false);
    }

    @Override
    protected Action buildParkPath() {
        return route(RouteKey.SHOOT_AND_PARK_MIRROR_Y);
    }
}
