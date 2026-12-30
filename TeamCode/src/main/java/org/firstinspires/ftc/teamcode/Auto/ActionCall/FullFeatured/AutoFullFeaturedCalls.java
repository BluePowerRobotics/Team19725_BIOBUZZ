package org.firstinspires.ftc.teamcode.Auto.ActionCall.FullFeatured;

import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.EatAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToEatPointAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestEatPointAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.AutoAimAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.AutoCycleAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.AutoTurretAimShootWithChassisAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ContinuousRouteAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestShootAreaAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestShootAreaViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToOtherShootAreaAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToOtherShootAreaViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToUnvisitedEatPointAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToUnvisitedEatPointViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToStopPose;

/**
 * {@link org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard#FULL_FEATURED} 板块的
 * <b>Action 调用程序</b>：完整功能族（吃球循环 + 自动瞄准 + 换区）的步骤表。
 *
 * <p>本板块一律使用<b>完整版</b>动作（三等分点 Hive 检查、自动瞄准、换区规划），
 * 与 {@code FullFeatured} 家族的现有行为一致。
 */
public final class AutoFullFeaturedCalls {

    private AutoFullFeaturedCalls() {
    }

    /**
     * 把步骤解析成可入队 Action。
     *
     * @throws UnsupportedOperationException 该步骤不属于本板块（例如固定路线族的停靠窗口）
     */
    public static Action build(AutoStep step, AutoContext ctx) {
        switch (step) {
            case OPENING_SHOOT:
                return AutoAimAction.opening(ctx.drive(), ctx.turretBig(), ctx.turretSmall(), ctx.sweeper());

            case AIM_SHOOT:
                return AutoAimAction.singleShots(ctx.drive(), ctx.turretBig(), ctx.turretSmall(),
                        ctx.sweeper(), ctx.shots());

            case CHASSIS_AIM_SHOOT:
                return AutoTurretAimShootWithChassisAction.opening(ctx.drive(), ctx.turretBig(),
                        ctx.turretSmall(), ctx.sweeper());

            case CHASSIS_AIM_SINGLE:
                return new AutoTurretAimShootWithChassisAction(ctx.drive(), ctx.turretBig(),
                        ctx.turretSmall());

            case HIVE_DOWN_SHOOT:
                return FixedShootAction.opening(ctx.drive(), ctx.turretBig(), ctx.turretSmall(),
                        ctx.sweeper(), ctx.shootPoint());

            case GO_TO_SHOOT_AREA:
                return new GoToShootAreaAction(ctx.team(), ctx.areaIndex(), ctx.goal(),
                        ctx.throughHive(), ctx.turretBig(), ctx.turretSmall());

            case GO_TO_SHOOT_AREA_VIA_HIVE:
                return new GoToNearestShootAreaViaHiveAction(ctx.team(), ctx.goal(), ctx.sweeper());

            case GO_TO_SHOOT_AREA_AVOID_HIVE:
                return new GoToNearestShootAreaAvoidHiveAction(ctx.team(), ctx.goal(), ctx.sweeper());

            case GO_TO_OTHER_AREA_VIA_HIVE:
                return new GoToOtherShootAreaViaHiveAction(ctx.team(), ctx.goal());

            case GO_TO_OTHER_AREA_AVOID_HIVE:
                return new GoToOtherShootAreaAvoidHiveAction(ctx.team(), ctx.goal());

            case GO_TO_NEAREST_EAT_POINT:
                return new GoToNearestEatPointAction(ctx.sweeper());

            case SHOOT_SINGLE:
                return new AutoAimAction(ctx.drive(), ctx.turretBig(), ctx.turretSmall(), ctx.sweeper());

            case GO_TO_UNVISITED_EAT_POINT_AVOID_HIVE:
                return new GoToUnvisitedEatPointAvoidHiveAction(ctx.team(), ctx.sweeper());

            case GO_TO_UNVISITED_EAT_POINT_VIA_HIVE:
                return new GoToUnvisitedEatPointViaHiveAction(ctx.team(), ctx.sweeper());

            case CONTINUOUS_ROUTE:
                return new ContinuousRouteAction(ctx.team(), ctx.sweeper(), ctx.turretBig(),
                        ctx.turretSmall(), ctx.goal(), ctx.areaIndex());

            case CYCLE_ROUTE:
                return new AutoCycleAction(ctx.team(), ctx.sweeper(), ctx.turretBig(),
                        ctx.turretSmall(), ctx.goal(), ctx.areaIndex());

            case GO_TO_EAT_POINT:
                return new GoToEatPointAction(ctx.eatPointIndex(), ctx.sweeper());

            case EAT:
                return new EatAction(ctx.sweeper());

            case CYCLE_END:
                return new AutoCycleAction(ctx.team(), ctx.sweeper(), ctx.turretBig(), ctx.turretSmall(),
                        ctx.goal(), ctx.areaIndex());

            case GO_TO_STOP_POSE:
                return new GoToStopPose(ctx.team(), ctx.drive(), ctx.stopPose());

            case PARK:
                return new ParkInZoneAction(ctx.drive(), ctx.team(), ctx.matchTime(),
                        ctx.parkDurationMs(), ctx.parkLeadMs());

            default:
                throw new UnsupportedOperationException(
                        "FULL_FEATURED 板块不提供步骤 " + step);
        }
    }
}
