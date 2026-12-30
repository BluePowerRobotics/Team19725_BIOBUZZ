package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 「原地发射 + 待机 + 最后 4 s 停靠」家族基类（<b>非 MirrorY 起点</b>）。
 *
 * <p>与 {@link ShootAndParkMirrorYBase} 的区别：
 * <ul>
 *   <li>起点/停靠位姿用 {@link HypParams#startPoseRed} / {@link HypParams#StopPoseRed}（非镜像）；</li>
 *   <li>不做 HIVE 检测、没有备用路线，按 {@link #shootDelayMs} 定时发射；</li>
 *   <li>停靠不使用 {@code pathParkMirrorY} 分段，而是直接 {@code GoToStopPose} +
 *       外车道固定途经点一次到位。</li>
 * </ul>
 *
 * <p>发射使用 {@code FixedShootAction}（固定参数，不依赖视觉），因此 {@link #manualFeed()} 为 {@code false}。
 */
@Config
public abstract class ShootAndParkBase extends AutoOpModeBase {

    /** START 后多少毫秒触发发射（Dashboard 可调）。 */
    public static long shootDelayMs = 5000;

    /** 状态：IDLE 待机、SHOOTING 发射中、PARKING 停靠、STOP 结束。 */
    private enum State { IDLE, SHOOTING, PARKING, STOP }

    private State state = State.IDLE;
    private int shotsFired;

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected String programName() {
        return "ShootAndPark";
    }

    @Override
    protected Pose2d startPose() {
        return teamColor() == TeamColor.RED ? HypParams.startPoseRed : HypParams.startPoseBlue;
    }

    @Override
    protected Pose2d stopPose() {
        return teamColor() == TeamColor.RED ? HypParams.StopPoseRed : HypParams.StopPoseBlue;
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
    protected void onParkWindow() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        Pose2d guardPose = RobotPosition.getInstance().getPose2d();
        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GO_TO_STOP_POSE,
                ctxBuilder()
                        .stopPose(stopPose())
                        .stopVia(RoutineRoutes.outerLaneVia(teamColor(), guardPose, stopPose()))
                        .build()));
        parkScheduled = true;
        state = State.PARKING;
    }

    @Override
    protected boolean step() {
        long matchMs = (long) matchTime.milliseconds();

        if (!actionRunner.isBusy()) {
            switch (state) {
                case IDLE:
                    if (startShoot && shotsFired < startShots && matchMs >= shootDelayMs) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.OPENING_SHOOT, ctx));
                        shotsFired = startShots;
                        state = State.SHOOTING;
                    }
                    break;

                case SHOOTING:
                    // 发完 / 单发完成都回 IDLE；停靠由基类的停靠窗口统一触发
                    state = State.IDLE;
                    break;

                case PARKING:
                    turretBig.updateManualStartPose();
                    turretSmall.updateManualStartPose();
                    state = State.STOP;
                    break;

                case STOP:
                default:
                    break;
            }
        }
        return state == State.STOP;
    }

    @Override
    protected void addTelemetry() {
        telemetry.addData("Shots", shotsFired + "/" + startShots);
        telemetry.addData("ShootDelay(ms)", shootDelayMs);
    }
}
