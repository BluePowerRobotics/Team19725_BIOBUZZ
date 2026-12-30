package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.FusionLocalizer.AdaptiveEKFLocalizer;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.utility.DeferredAction;

/**
 * 「原地发射 + 停靠（MirrorY 起点）」家族基类。
 *
 * <h3>行为</h3>
 * <ol>
 *   <li><b>开局 HIVE 检测</b>：START 后 {@link AutoOpModeBase#hiveTagTimeoutMs} 内确认机器在 HIVE 抬升侧
 *       （MT1 解算成功且状态非 MIDDLE / UNKNOWN）→ 不移动，原地发射；</li>
 *   <li>超时且 {@link AutoOpModeBase#enableHiveDownRoute} 为真 → 走 {@link RouteKey#HIVE_DOWN}
 *       （下到 HIVE 下方 + 原地转 180°），用 {@code HIVE_DOWN_START} 固定参数发射，
 *       等待 {@link #hiveDownWaitSec} 后走 {@link RouteKey#PARK_AFTER_HIVE_DOWN} 专用停车；</li>
 *   <li>正常分支：发射结束 → {@link RouteKey#PARK_SEG1} 到停靠格外等待 → 最后 4 s 走
 *       {@link RouteKey#PARK_LAST_SEG} 进位；第一段没跑完则兜底走整条 {@link RouteKey#PARK_FULL}；</li>
 *   <li>全程可选盟友禁区守卫（{@link AutoOpModeBase#enableAllyZoneGuard}）：闯入即中断当前动作，
 *       走外车道到最近安全点脱困，脱困期间不投递常规动作。</li>
 * </ol>
 *
 * <p><b>发射机制</b>：本族统一使用手动递球（{@code ManualFeedShootAction}）——检测到 HIVE 标签即刻预载飞轮、
 * 达速即扣扳机，不再按固定延时触发；所以 {@link #manualFeed()} 恒为 {@code true}。
 */
@Config
public abstract class ShootAndParkMirrorYBase extends AutoOpModeBase {

    /** hiveDown 分支发射结束后的原地纯等待时长 (s)：Dashboard 可调。 */
    public static double hiveDownWaitSec = 3.0;

    /** 状态机状态。 */
    private enum State { HIVE_WAIT, IDLE, HIVE_DOWN, SHOOTING, PARK_WAIT, PARK_BY_HIVE_DOWN, PARKING, STOP }

    private State state = State.HIVE_WAIT;
    /** 本局实际走的路线（遥测）：undecided / normal / hiveDown… */
    private String routeLabel = "undecided";
    private int shotsFired;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作）。 */
    private boolean zoneEscapeActive;

    /** 本帧 HIVE 检测结果（遥测用）。 */
    private boolean hiveEstimated;
    private MT1Localizer.HiveState hiveState = MT1Localizer.HiveState.UNKNOWN;
    private double hiveAngleRad = Double.NaN;
    /** HIVE 检测剩余时间 (ms)，遥测用。 */
    private long hiveDetectRemainMs;

    @Override
    protected AutoBoard board() {
        return AutoBoard.CONSERVATIVE;
    }

    @Override
    protected String programName() {
        return "ShootAndParkMirrorY";
    }

    @Override
    protected Pose2d startPose() {
        return AutoRoutes.startPose(RouteKey.SHOOT_AND_PARK_MIRROR_Y, teamColor());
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
    protected boolean manualFeed() {
        return true;
    }

    /** 投递「HIVE 下方发射后」的专用停车路线（2 段、不含掉头），并置位停靠已调度。 */
    private void scheduleParkAfterHiveDown() {
        actionRunner.add(new SequentialAction(
                new SleepAction(hiveDownWaitSec),
                new DeferredAction(() -> AutoRoutes.route(RouteKey.PARK_AFTER_HIVE_DOWN, teamColor()))));
        parkScheduled = true;
        routeLabel = "hiveDown+wait+parkAfterHiveDown";
    }

    /** 带固定靶点的发射上下文。 */
    private AutoContext shootCtx(FixedShootAction.JsonPoint point) {
        return ctxBuilder().shootPoint(point).build();
    }

    @Override
    protected void onParkWindow() {
        // 剩 4 s：停掉机构
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();

        if (routeLabel.startsWith("hiveDown")) {
            // 已走备用分支：停车路线由 PARK_BY_HIVE_DOWN 统一投递
            parkScheduled = true;
        } else if (state == State.PARK_WAIT) {
            // 第一段已跑完、停在停靠格外 → 只补走末段（约 8 in）
            actionRunner.add(AutoRoutes.route(RouteKey.PARK_LAST_SEG, teamColor()));
            parkScheduled = true;
            state = State.PARKING;
        } else {
            // 第一段还没跑完（时间不够）→ 兜底走整条停靠路径
            actionRunner.clear();
            actionRunner.add(AutoRoutes.route(RouteKey.PARK_FULL, teamColor()));
            parkScheduled = true;
            state = State.PARKING;
        }
    }

    @Override
    protected boolean step() {
        long matchMs = (long) matchTime.milliseconds();

        // ===== 开局 HIVE 抬升侧检测 =====
        // 判据：MT1 解算成功且状态既不是 MIDDLE 也不是 UNKNOWN。
        // MT1 复用融合定位器内部实例：本帧 RobotPosition.update() 已刷新，不要再调 mt1.update()。
        AdaptiveEKFLocalizer fusion = RobotPosition.getInstance().getFusionLocalizer();
        MT1Localizer mt1 = (fusion == null) ? null : fusion.getMT1();
        hiveEstimated = false;
        hiveState = MT1Localizer.HiveState.UNKNOWN;
        hiveAngleRad = Double.NaN;
        if (mt1 != null) {
            hiveEstimated = mt1.isHiveEstimated();
            hiveState = mt1.getHiveState();
            hiveAngleRad = mt1.getHiveAngle();
        }
        boolean hiveLifted = hiveEstimated
                && hiveState != MT1Localizer.HiveState.MIDDLE
                && hiveState != MT1Localizer.HiveState.UNKNOWN;
        long hiveDetectRemain = Math.max(0L, hiveTagTimeoutMs - matchMs);
        hiveDetectRemainMs = hiveDetectRemain;

        if (state == State.HIVE_WAIT) {
            if (hiveLifted) {
                routeLabel = "normal";
                state = State.IDLE;
            } else if (matchMs >= hiveTagTimeoutMs) {
                if (!enableHiveDownRoute) {
                    routeLabel = "normal(no hiveDown)";
                    state = State.IDLE;
                } else {
                    routeLabel = "hiveDown";
                    actionRunner.add(AutoRoutes.route(RouteKey.HIVE_DOWN, teamColor()));
                    state = State.HIVE_DOWN;
                }
            }
        }

        // ===== 盟友活动区守卫：闯入即中断当前动作并脱困 =====
        Pose2d guardPose = RobotPosition.getInstance().getPose2d();
        AutoParams.AllyZone conflict = !enableAllyZoneGuard || parkScheduled || !AutoParams.useAllyZones
                ? null
                : AutoParams.firstConflictingZone(teamColor(), guardPose, matchMs);
        if (conflict != null && !zoneEscapeActive) {
            zoneEscapeActive = true;
            turretBig.stop();
            turretSmall.stop();
            sweeper.setStop();
            sweeper.update();
            actionRunner.clear();
            Pose2d safePose = AutoParams.nearestSafePose(teamColor(), guardPose, matchMs);
            actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GO_TO_STOP_POSE,
                    ctxBuilder()
                            .stopPose(safePose)
                            .stopVia(RoutineRoutes.outerLaneVia(teamColor(), guardPose, safePose))
                            .build()));
        } else if (conflict == null) {
            zoneEscapeActive = false;
        }

        if (!actionRunner.isBusy() && !zoneEscapeActive) {
            switch (state) {
                case IDLE:
                    // 检测到 HIVE 标签即刻投递（立刻预载飞轮，达速即扣扳机）
                    if (startShoot && shotsFired < startShots && hiveEstimated) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.OPENING_SHOOT,
                                shootCtx(FixedShootAction.JsonPoint.MIRROR_Y_START)));
                        shotsFired = startShots;
                        state = State.SHOOTING;
                    }
                    break;

                case HIVE_DOWN:
                    if (startShoot) {
                        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.HIVE_DOWN_SHOOT,
                                shootCtx(FixedShootAction.JsonPoint.HIVE_DOWN_START)));
                        shotsFired = startShots;
                        state = State.SHOOTING;
                    } else {
                        scheduleParkAfterHiveDown();
                        state = State.PARK_BY_HIVE_DOWN;
                    }
                    break;

                case SHOOTING:
                    if (routeLabel.startsWith("hiveDown")) {
                        scheduleParkAfterHiveDown();
                        state = State.PARK_BY_HIVE_DOWN;
                    } else {
                        // 只走停靠第 1 段（停在停靠格外），最后 4 s 再走末段进位
                        actionRunner.add(AutoRoutes.route(RouteKey.PARK_SEG1, teamColor()));
                        state = State.PARK_WAIT;
                    }
                    break;

                case PARK_BY_HIVE_DOWN:
                case PARKING:
                    turretBig.updateManualStartPose();
                    turretSmall.updateManualStartPose();
                    state = State.STOP;
                    break;

                case HIVE_WAIT:
                case PARK_WAIT:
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
        telemetry.addData("HiveDetect(ms)", hiveDetectRemainMs);
        telemetry.addData("Hive estimated", hiveEstimated);
        telemetry.addData("Hive state", hiveState);
        telemetry.addData("Hive angle(deg)", Math.toDegrees(hiveAngleRad));
        telemetry.addData("Route", routeLabel);
    }
}
