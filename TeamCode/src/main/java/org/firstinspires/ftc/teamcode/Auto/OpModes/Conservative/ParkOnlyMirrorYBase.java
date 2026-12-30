package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 「只停靠（MirrorY 起点）」家族基类：<b>开局立即走停靠第 1 段 → 段末待机 → 最后 4 s 走末段进位</b>。
 *
 * <p>不做开局 HIVE 检测、不做自适应停靠，两段都是固定路径：
 * 第 1 段 {@link RouteKey#PARK_SEG1}、末段 {@link RouteKey#PARK_SEG2}。
 *
 * <p>颜色差异只在子类（起点、停靠位姿、瞄准点）。
 */
@Config
public abstract class ParkOnlyMirrorYBase extends AutoOpModeBase {

    /** 状态：RUN_SEG1 第一段行驶中、WAIT 段末待机、PARKING 末段（停靠）行驶中、STOP 结束。 */
    private enum State { RUN_SEG1, WAIT, PARKING, STOP }

    private State state = State.RUN_SEG1;

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected String programName() {
        return "ParkOnlyMirrorY";
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutes.startPose(RouteKey.PARK_SEG1, teamColor());
    }

    @Override
    protected Pose2d stopPose() {
        return teamColor() == TeamColor.RED ? HypParams.StopPoseRedMirrorY : HypParams.StopPoseBlueMirrorY;
    }

    @Override
    protected Pose2d aimGoal() {
        return teamColor() == TeamColor.RED ? HypParams.RedAudienceUp : HypParams.BlueAudienceUp;
    }

    @Override
    protected String stateName() {
        return state.name();
    }

    @Override
    protected void onStart() {
        // 开局立即走第 1 段；段末不停顿，到点直接进 WAIT
        actionRunner.add(AutoRoutes.route(RouteKey.PARK_SEG1, teamColor()));
    }

    @Override
    protected void onParkWindow() {
        // 剩 4 s：停掉机构，清掉未跑完的第 1 段，改走末段进位
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(AutoRoutes.route(RouteKey.PARK_SEG2, teamColor()));
        parkScheduled = true;
        state = State.PARKING;
    }

    @Override
    protected boolean step() {
        if (!actionRunner.isBusy()) {
            if (state == State.RUN_SEG1) {
                state = State.WAIT;
            } else if (state == State.PARKING) {
                state = State.STOP;
            }
        }
        return state == State.STOP;
    }
}
