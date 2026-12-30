package org.firstinspires.ftc.teamcode.Auto.ActionCall.Conservative;

import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.EatAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestEatPointAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Avoid.AllyZoneHoldAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.RoutineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.SweepMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestShootAreaAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestShootAreaViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.ManualFeedShootAction;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.utility.ApproachPreloadAction;

/**
 * {@link org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard#CONSERVATIVE} 板块的
 * <b>Action 调用程序</b>：一次得分族（ShootAndPark / PushGroundBall / TakeGroundBall /
 * ParkOnly / FullSpline）的步骤表。
 *
 * <p><b>行驶动作选型</b>：一律使用<b>完整版</b>（{@code AutoFullFeatured.AutoActions}）——
 * 全库核查结果：场上真实程序（{@code ShootAndParkMirrorY-C}、{@code Routine-C} 等）全部引用完整版，
 * {@code AutoConservative.AutoActions} 下的同名「保守版」只被 PathOnly 程序引用。
 * 发射默认走 {@code FixedShootAction}，{@link AutoContext#manualFeed()} 为真时改用
 * {@code ManualFeedShootAction}（检测到 HIVE 标签即预载发射）。
 *
 * <p>本板块独有的动作只有 {@code AllyZoneHoldAction}、{@code RoutineMoveAction}、{@code SweepMoveAction}。
 */
public final class AutoConservativeCalls {

    private AutoConservativeCalls() {
    }

    /**
     * 把步骤解析成可入队 Action。
     *
     * @throws UnsupportedOperationException 该步骤不属于本板块
     */
    public static Action build(AutoStep step, AutoContext ctx) {
        switch (step) {
            case OPENING_SHOOT:
            case HIVE_DOWN_SHOOT:
                return shoot(ctx);

            case GO_TO_SHOOT_AREA:
                return new GoToShootAreaAction(ctx.team(), ctx.areaIndex(), ctx.goal(),
                        ctx.throughHive(), ctx.turretBig(), ctx.turretSmall());

            case GO_TO_SHOOT_AREA_VIA_HIVE:
                return new GoToNearestShootAreaViaHiveAction(ctx.team(), ctx.goal(),
                        ctx.areaIndex(), ctx.sweeper());

            case GUARDED_GO_TO_SHOOT_AREA_VIA_HIVE:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        new GoToNearestShootAreaViaHiveAction(ctx.team(), ctx.goal(),
                                ctx.areaIndex(), ctx.sweeper()),
                        () -> new GoToNearestShootAreaViaHiveAction(ctx.team(), ctx.goal(),
                                ctx.areaIndex(), ctx.sweeper()),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case GO_TO_SHOOT_AREA_AVOID_HIVE:
                return new GoToNearestShootAreaAvoidHiveAction(ctx.team(), ctx.goal(), ctx.sweeper());

            case GO_TO_NEAREST_EAT_POINT:
                return new GoToNearestEatPointAction(ctx.sweeper());

            case EAT:
                return new EatAction(ctx.sweeper());

            case GO_TO_STOP_POSE:
                return ctx.stopVia() == null
                        ? new GoToStopPose(ctx.team(), ctx.drive(), ctx.stopPose())
                        : new GoToStopPose(ctx.team(), ctx.drive(), ctx.stopPose(), ctx.stopVia());

            case PARK:
                return new ParkInZoneAction(ctx.drive(), ctx.team(), ctx.matchTime(),
                        ctx.parkDurationMs(), ctx.parkLeadMs());

            case WAIT_PARK_WINDOW:
                return parkWindow(ctx);

            case MOVE_TO_POSE:
                return new RoutineMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper());

            case SHOOT_SINGLE:
                return ctx.shootPoint() == null
                        ? new FixedShootAction(ctx.drive(), ctx.turretBig(), ctx.turretSmall(), ctx.sweeper())
                        : new FixedShootAction(ctx.drive(), ctx.turretBig(), ctx.turretSmall(),
                        ctx.sweeper(), ctx.shootPoint());

            case SWEEP:
                return new SweepMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper());

            case GUARDED_MOVE_TO_POSE:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        new RoutineMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper()),
                        () -> new RoutineMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper()),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case GUARDED_MOVE_TO_POSE_NO_SWEEP:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        new RoutineMoveAction(ctx.team(), ctx.targetPose(), null),
                        () -> new RoutineMoveAction(ctx.team(), ctx.targetPose(), null),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case GUARDED_SPLINE_MOVE:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        new SplineMoveAction(ctx.targetPose(), ctx.sweeper(), ctx.splineSegments()),
                        () -> new SplineMoveAction(ctx.targetPose(), ctx.sweeper(), ctx.splineSegments()),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case GUARDED_SPLINE_MOVE_NO_SWEEP:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        new SplineMoveAction(ctx.targetPose(), null, ctx.splineSegments()),
                        () -> new SplineMoveAction(ctx.targetPose(), null, ctx.splineSegments()),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case GUARDED_SWEEP:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        new SweepMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper()),
                        () -> new SweepMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper()),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case PRELOAD_GUARDED_MOVE_TO_POSE:
                return new ApproachPreloadAction(
                        new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                                new RoutineMoveAction(ctx.team(), ctx.targetPose(), null),
                                () -> new RoutineMoveAction(ctx.team(), ctx.targetPose(), null),
                                ctx.matchTime(), ctx.allyZoneGuard()),
                        ctx.turretBig(), ctx.turretSmall(), ctx.targetPose());

            default:
                throw new UnsupportedOperationException(
                        "CONSERVATIVE 板块不提供步骤 " + step);
        }
    }

    /** 发射：按 {@link AutoContext#manualFeed()} 选手动递球或固定点发射。 */
    private static Action shoot(AutoContext ctx) {
        if (ctx.shootPoint() == null) {
            return ctx.manualFeed()
                    ? ManualFeedShootAction.opening(ctx.drive(), ctx.turretBig(), ctx.turretSmall(), ctx.sweeper())
                    : FixedShootAction.opening(ctx.drive(), ctx.turretBig(), ctx.turretSmall(), ctx.sweeper());
        }
        return ctx.manualFeed()
                ? ManualFeedShootAction.opening(ctx.drive(), ctx.turretBig(), ctx.turretSmall(),
                ctx.sweeper(), ctx.shootPoint())
                : FixedShootAction.opening(ctx.drive(), ctx.turretBig(), ctx.turretSmall(),
                ctx.sweeper(), ctx.shootPoint());
    }

    /**
     * 停靠窗口：把进位路线包进盟友禁区守卫。
     * 冲突时原地等待，解除后用同一段路线续跑（续跑构造器每次新建 Action，避免复用已结束的动作）。
     */
    private static Action parkWindow(AutoContext ctx) {
        return new AllyZoneHoldAction(
                ctx.team(),
                ctx.drive(),
                AutoRoutes.route(ctx.parkRouteKey(), ctx.team()),
                () -> AutoRoutes.route(ctx.parkRouteKey(), ctx.team()),
                ctx.matchTime(),
                ctx.allyZoneGuard());
    }
}
