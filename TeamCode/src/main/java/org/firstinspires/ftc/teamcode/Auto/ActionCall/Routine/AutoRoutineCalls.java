package org.firstinspires.ftc.teamcode.Auto.ActionCall.Routine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.EatAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Avoid.AllyZoneHoldAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.RoutineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.SweepMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToNearestShootAreaViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.ManualFeedShootAction;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.utility.DeferredAction;

/**
 * {@link org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard#ROUTINE} 板块的
 * <b>Action 调用程序</b>：固定路线族（Routine / RoutineMirrorY / RoutineHiveAlign /
 * RoutinePushGroundBall）的步骤表。
 *
 * <p>与 {@code CONSERVATIVE} 的差别只在「用哪些步骤」：本族不换发射区、不吃球循环，
 * 而是固定路线串 + 盟友禁区守卫 + 固定点发射；因此这里不提供
 * {@code GO_TO_OTHER_AREA_*} / {@code CYCLE_END} 等换区步骤。
 * 行驶动作与 {@code CONSERVATIVE} 一样取<b>完整版</b>。
 */
public final class AutoRoutineCalls {

    private AutoRoutineCalls() {
    }

    /**
     * 把步骤解析成可入队 Action。
     *
     * @throws UnsupportedOperationException 该步骤不属于本板块（例如换区、吃球循环）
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
                return new GoToNearestShootAreaViaHiveAction(ctx.team(), ctx.goal(), ctx.sweeper());

            case EAT:
                return new EatAction(ctx.sweeper());

            case GO_TO_STOP_POSE:
                return new GoToStopPose(ctx.team(), ctx.drive(), ctx.stopPose());

            case WAIT_PARK_WINDOW:
                return parkWindow(ctx);

            case MOVE_TO_POSE:
                return new RoutineMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper());

            case SHOOT_SINGLE:
                return ctx.shootPoint() == null
                        ? new FixedShootAction(ctx.drive(), ctx.turretBig(), ctx.turretSmall(), ctx.sweeper())
                        : new FixedShootAction(ctx.drive(), ctx.turretBig(), ctx.turretSmall(),
                        ctx.sweeper(), ctx.shootPoint());

            case GUARDED_ROUTE:
                return new AllyZoneHoldAction(ctx.team(), ctx.drive(),
                        AutoRoutes.route(ctx.routeKey(), ctx.team()),
                        () -> AutoRoutes.route(ctx.routeKey(), ctx.team()),
                        ctx.matchTime(), ctx.allyZoneGuard());

            case PUSH_TO_SECOND_SHOOT_SEQUENCE:
                return new SequentialAction(
                        new DeferredAction(() -> AutoRoutes.route(RouteKey.ROUTINE_PUSH_SEG_ONLY, ctx.team())),
                        new ParallelAction(
                                new DeferredAction(() -> AutoRoutes.route(RouteKey.ROUTINE_PUSH_AFTER, ctx.team())),
                                new SequentialAction(
                                        new SleepAction(1.0),
                                        new InstantAction(() -> ctx.sweeper().raiseShovelIfNotUp()))));

            case SWEEP:
                return new SweepMoveAction(ctx.team(), ctx.targetPose(), ctx.sweeper());

            default:
                throw new UnsupportedOperationException(
                        "ROUTINE 板块不提供步骤 " + step);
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

    /** 停靠窗口：进位路线 + 盟友禁区守卫（冲突等待、解除续跑）。 */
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
