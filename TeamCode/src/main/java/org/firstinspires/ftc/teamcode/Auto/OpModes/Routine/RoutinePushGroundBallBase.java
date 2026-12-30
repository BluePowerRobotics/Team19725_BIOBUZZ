package org.firstinspires.ftc.teamcode.Auto.OpModes.Routine;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePushGroundBall.RoutinePushGroundBallRoutes;

/**
 * 「规定路线 + 推球」家族基类：路线与 {@link RoutineBase} 相同，但第一段换成
 * <b>推球两段</b>——先跑推球段（不放铲、不开吸球、段末速度 0），
 * 紧接着接回「去线 + Pen Stroke」前往第二发射点，并在该段开跑 1 s 后并行抬铲。
 *
 * <p>推球组有独立的路径数据类（{@code Routine_PushGroundBall_PathJsonData}），因此
 * 起点、四条路线键、停靠键全部换成 {@code ROUTINE_PUSH_*} 版本。
 */
@Config
public abstract class RoutinePushGroundBallBase extends RoutineBase {

    @Override
    protected String programName() {
        return "RoutinePushGroundBall";
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutes.startPose(RouteKey.ROUTINE_PUSH_TO_SECOND_SHOOT, teamColor());
    }

    @Override
    protected void onInit() {
        // 本组用推球路径数据类，段末不停顿开关也要设到该数据类上
        RoutinePushGroundBallRoutes.applyProgramDefaults();
    }

    @Override
    protected void enqueueToSecondShoot() {
        // 推球段不放铲、不开吸球；段末直接进入「去线 + Pen Stroke」，开跑 1 s 后抬铲
        actionRunner.add(AutoActionDispatcher.action(board(),
                AutoStep.PUSH_TO_SECOND_SHOOT_SEQUENCE, ctx));
    }

    @Override
    protected RouteKey key3ToFirst() {
        return RouteKey.ROUTINE_PUSH_3_TO_FIRST;
    }

    @Override
    protected RouteKey key3BackToSecond() {
        return RouteKey.ROUTINE_PUSH_3_BACK_TO_SECOND;
    }

    @Override
    protected RouteKey keyContinue() {
        return RouteKey.ROUTINE_PUSH_CONTINUE;
    }

    @Override
    protected RouteKey keyParkingSmart() {
        return RouteKey.ROUTINE_PUSH_PARKING_SMART;
    }
}
