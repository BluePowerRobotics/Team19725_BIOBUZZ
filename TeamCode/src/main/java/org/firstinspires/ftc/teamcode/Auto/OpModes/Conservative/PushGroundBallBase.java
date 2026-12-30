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
 * 「原地发射 → 等待 → 连续推球 → 停靠」家族基类。
 *
 * <h3>行为</h3>
 * <ol>
 *   <li><b>IDLE</b>：先判 HIVE 抬升侧（{@code HiveSideSwap.isHiveLifted()}）——不在抬升侧则换侧一次后重试；
 *       到 {@link #shootDelayMs} 用 {@code GROUND_START} 固定参数发射；</li>
 *   <li><b>SHOOTING</b>：等 {@link #postShootDelaySec} 后跑
 *       {@link RouteKey#SP_PUSH_TWO_SEGS}（推球两段合并成一条轨迹，段间不停顿）；
 *       同时并行在开跑 1 s 后抬铲（抬铲不打断路径）；推球段不放铲、不开吸球；</li>
 *   <li><b>PUSH</b>：第 2 段终点立即接 {@link RouteKey#SP_PUSH_PARK} 停靠段；</li>
 *   <li><b>PARKING</b>：炮台回手动起始姿态后结束。</li>
 * </ol>
 *
 * <p>本族<b>不按剩余时间停靠</b>——停靠是路径节点，因此 {@link #onParkWindow()} 为空实现；
 * {@code parkScheduled} 在进入推球段时置位，用于让基类从那一刻起每帧复位炮台。
 */
@Config
public abstract class PushGroundBallBase extends AutoOpModeBase {

    /** START 后多少毫秒触发发射（Dashboard 可调）。 */
    public static long shootDelayMs = 5000;
    /** 发射结束到出发推球的原地等待 (s)，Dashboard 可调。 */
    public static double postShootDelaySec = 1.0;

    /** 状态：IDLE 待机、SHOOTING 发射中、PUSH 推球两段、PARKING 停靠段、STOP 结束。 */
    private enum State { IDLE, SHOOTING, PUSH, PARKING, STOP }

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
        return "ShootAndParkPushGroundBall";
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutes.startPose(RouteKey.SP_PUSH_FULL, teamColor());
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
    protected void onParkWindow() {
        // 本族停靠由路径节点决定，不按剩余时间停靠
    }

    @Override
    protected boolean step() {
        long matchMs = (long) matchTime.milliseconds();

        if (!actionRunner.isBusy()) {
            boolean hiveLifted = HiveSideSwap.isHiveLifted();
            switch (state) {
                case IDLE:
                    if (startShoot && shotsFired < startShots && !hiveLifted && !hiveSwapped) {
                        // 不在 HIVE 抬升侧 → 沿线换侧一次后重试
                        hiveSwapped = true;
                        actionRunner.add(HiveSideSwap.buildSwapAction(teamColor(), drive,
                                RobotPosition.getInstance().getPose2d()));
                        break;
                    }
                    if (matchMs >= shootDelayMs) {
                        if (startShoot && shotsFired < startShots) {
                            actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.OPENING_SHOOT,
                                    ctxBuilder().shootPoint(FixedShootAction.JsonPoint.GROUND_START).build()));
                            shotsFired = startShots;
                        }
                        state = State.SHOOTING;
                    }
                    break;

                case SHOOTING:
                    actionRunner.add(new ParallelAction(
                            new SequentialAction(
                                    new SleepAction(postShootDelaySec),
                                    new DeferredAction(() -> AutoRoutes.route(RouteKey.SP_PUSH_TWO_SEGS, teamColor()))),
                            new SequentialAction(
                                    new SleepAction(postShootDelaySec + 1.0),
                                    new InstantAction(() -> sweeper.raiseShovelIfNotUp()))));
                    parkScheduled = true;
                    state = State.PUSH;
                    break;

                case PUSH:
                    actionRunner.add(new DeferredAction(
                            () -> AutoRoutes.route(RouteKey.SP_PUSH_PARK, teamColor())));
                    state = State.PARKING;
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
        telemetry.addData("PostShootDelay(s)", postShootDelaySec);
    }
}
