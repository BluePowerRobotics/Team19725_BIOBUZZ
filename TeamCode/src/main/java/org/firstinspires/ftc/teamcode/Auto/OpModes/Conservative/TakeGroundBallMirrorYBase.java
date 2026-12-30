package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.HiveSideSwap;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.DeferredAction;

/**
 * 「原地发射 → 待机 → 最后 4.5 s 取球 + 停靠」家族基类。
 *
 * <h3>行为</h3>
 * <ol>
 *   <li><b>IDLE</b>：先判 HIVE 抬升侧，不在抬升侧则换侧一次后重试；
 *       到 {@link #shootDelayMs} 用 {@code GROUND_START} 固定参数发射；</li>
 *   <li><b>SHOOTING</b> → 回 IDLE 待机；</li>
 *   <li>剩 {@link HypParams#PARK_TIME_THRESHOLD_LONG_MS}（4500 ms）：
 *       开吸球跑 {@link RouteKey#SP_TAKE_SEG_ONLY}（不放铲，段末停吸），
 *       紧接着 {@link RouteKey#SP_TAKE_AFTER}（去发射点 + 停靠段），
 *       该段开跑 1 s 后并行抬铲（抬铲不打断路径）；</li>
 *   <li><b>PARKING</b>：炮台回手动起始姿态后结束。</li>
 * </ol>
 *
 * <p>本族用<b>长路径停靠阈值</b>（4500 ms），因此覆写 {@link #parkThresholdMs()}。
 */
@Config
public abstract class TakeGroundBallMirrorYBase extends AutoOpModeBase {

    /** START 后多少毫秒触发发射（Dashboard 可调）。 */
    public static long shootDelayMs = 5000;

    /** 状态：IDLE 待机、SHOOTING 发射中、PARKING 取球 + 停靠、STOP 结束。 */
    private enum State { IDLE, SHOOTING, PARKING, STOP }

    private State state = State.IDLE;
    private int shotsFired;
    /** 是否已做过一次 HIVE 换侧（只换一次，避免来回换）。 */
    private boolean hiveSwapped;

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected String programName() {
        return "ShootAndParkTakeGroundBall";
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutes.startPose(RouteKey.SP_TAKE_FULL, teamColor());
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

    /** 取球 + 去发射点 + 停靠路径较长，用 4500 ms 的长路径阈值。 */
    @Override
    protected long parkThresholdMs() {
        return HypParams.PARK_TIME_THRESHOLD_LONG_MS;
    }

    @Override
    protected void onParkWindow() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();

        // 取球段不放铲、只开吸球；段末停吸，直接接「前往发射点 + 停靠」段，开跑 1 s 后并行抬铲
        sweeper.setEat();
        sweeper.update();
        actionRunner.add(new SequentialAction(
                new DeferredAction(() -> AutoRoutes.route(RouteKey.SP_TAKE_SEG_ONLY, teamColor())),
                new InstantAction(() -> {
                    sweeper.setStop();
                    sweeper.update();
                }),
                new ParallelAction(
                        new DeferredAction(() -> AutoRoutes.route(RouteKey.SP_TAKE_AFTER, teamColor())),
                        new SequentialAction(
                                new SleepAction(1.0),
                                new InstantAction(() -> sweeper.raiseShovelIfNotUp())))));
        parkScheduled = true;
        state = State.PARKING;
    }

    @Override
    protected boolean step() {
        long matchMs = (long) matchTime.milliseconds();

        if (!actionRunner.isBusy()) {
            boolean hiveLifted = HiveSideSwap.isHiveLifted();
            switch (state) {
                case IDLE:
                    if (startShoot && shotsFired < startShots && !hiveLifted && !hiveSwapped) {
                        // 不在 HIVE 抬升侧 → 换侧一次后重试
                        hiveSwapped = true;
                        actionRunner.add(HiveSideSwap.buildSwapAction(teamColor(), drive,
                                RobotPosition.getInstance().getPose2d()));
                        break;
                    }
                    if (startShoot && shotsFired < startShots && matchMs >= shootDelayMs) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.OPENING_SHOOT,
                                ctxBuilder().shootPoint(FixedShootAction.JsonPoint.GROUND_START).build()));
                        shotsFired = startShots;
                        state = State.SHOOTING;
                    }
                    break;

                case SHOOTING:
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
        telemetry.addData("ParkThreshold(ms)", parkThresholdMs());
    }
}
