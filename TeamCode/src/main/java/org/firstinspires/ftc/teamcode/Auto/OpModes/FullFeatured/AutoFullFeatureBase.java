package org.firstinspires.ftc.teamcode.Auto.OpModes.FullFeatured;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoActionDispatcher;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoStep;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.OpModes.AutoOpModeBase;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.EatPointTracker;

/**
 * {@code AutoRed} / {@code AutoBlue} 所用的全功能吃球循环基类。
 *
 * <h3>每轮循环</h3>
 * <pre>
 *   起点自动瞄准爆发发射 ×{@link #startShots}
 *     → 前往最近「未访问」取球点（绕开 Hive）→ 吃球
 *     → 前往计划发射区（自动瞄准 + 炮台预转）→ 原地自动瞄准单发
 *     → {@link #cycles} 轮后 → 自适应停靠
 * </pre>
 *
 * <h3>与 Conservative 吃球循环的区别</h3>
 * <ul>
 *   <li>取球点做<b>访问记账</b>（{@link EatPointTracker}），保证不重复去同一个点；</li>
 *   <li>发射区由 {@code GoToShootAreaAction} 自动规划（外侧绕行），发射用 {@code AutoAimAction} 自动瞄准；</li>
 *   <li>停靠用 {@code ParkInZoneAction} 自适应停靠（按剩余时间在停靠区内选点）。</li>
 * </ul>
 *
 * <p>盟友活动区守卫：与旧实现一致，<b>仅</b>在{@code enableAllyZoneGuard} 为真时生效，闯入即中断动作、
 * 直奔最近安全点（不绕外车道）。
 */
@Config
public abstract class AutoFullFeatureBase extends AutoOpModeBase {

    public static final int AREA_CYCLE_MODE_OFF = 0;
    public static final int AREA_CYCLE_MODE_EVEN = 1;
    public static final int AREA_CYCLE_MODE_ODD = 2;
    public static final int AREA_CYCLE_MODE_EVERY = 3;

    /** 循环数（「取球 → 发射」为一轮）。 */
    public static int cycles = 2;
    /** 第二次及以后循环前往发射点时改去第一发射区域。 */
    public static boolean secondCycleFirstArea = false;
    /** 循环数驱动发射区域切换模式：0=OFF 1=EVEN 2=ODD 3=EVERY。 */
    public static int areaCycleMode = AREA_CYCLE_MODE_OFF;

    protected enum AutoState {
        START_SHOOT, TO_EAT_POINT, EATING, TO_SHOOT_AREA, AIM_SHOOT, CYCLE_END,
        /** 连续路线族使用：投递下一段 {@code ContinuousRouteAction}。 */
        CYCLE,
        PARKING, STOP
    }

    protected AutoState currentState = AutoState.START_SHOOT;
    /** 起点已完成的发射数。 */
    private int shotsFired;
    /** 已完成的「取球-发射」循环数。 */
    private int cyclesDone;
    /** 是否正在执行禁区脱困（脱困期间不投递常规动作）。 */
    protected boolean zoneEscapeActive;

    @Override
    protected AutoBoard board() {
        return AutoBoard.FULL_FEATURED;
    }

    @Override
    protected String programName() {
        return "AutoFullFeature";
    }

    @Override
    protected String stateName() {
        return currentState.name();
    }

    @Override
    protected Pose2d startPose() {
        return teamColor() == org.firstinspires.ftc.teamcode.Parameter.TeamColor.RED
                ? org.firstinspires.ftc.teamcode.Parameter.HypParams.startPoseRed
                : org.firstinspires.ftc.teamcode.Parameter.HypParams.startPoseBlue;
    }

    @Override
    protected Pose2d stopPose() {
        return teamColor() == org.firstinspires.ftc.teamcode.Parameter.TeamColor.RED
                ? org.firstinspires.ftc.teamcode.Parameter.HypParams.StopPoseRed
                : org.firstinspires.ftc.teamcode.Parameter.HypParams.StopPoseBlue;
    }

    /** 当前瞄准球门（由定位器按场上形势给出，每帧可变）。 */
    @Override
    protected Pose2d aimGoal() {
        return RobotPosition.getInstance().getGoalPose();
    }

    @Override
    protected void onStart() {
        // 清空上一局遗留的取球点访问记录
        EatPointTracker.clear();
    }

    /** 开局发射用的步骤（底盘主动转向版覆写为 {@link AutoStep#CHASSIS_AIM_SHOOT}）。 */
    protected AutoStep openingShootStep() {
        return AutoStep.OPENING_SHOOT;
    }

    /** 循环内发射用的步骤（底盘主动转向版覆写为 {@link AutoStep#CHASSIS_AIM_SINGLE}）。 */
    protected AutoStep aimShootStep() {
        return AutoStep.SHOOT_SINGLE;
    }

    /** 前往取球点的步骤（「经 Hive」版覆写为 {@link AutoStep#GO_TO_UNVISITED_EAT_POINT_VIA_HIVE}）。 */
    protected AutoStep eatPointStep() {
        return AutoStep.GO_TO_UNVISITED_EAT_POINT_AVOID_HIVE;
    }

    /** 前往发射区时是否从 Hive 底部穿过（默认绕外侧）。 */
    protected boolean throughHiveWhenGoingToShootArea() {
        return false;
    }

    /** 清空动作队列并投递自适应停靠（只执行一次）。 */
    protected final void enqueuePark() {
        turretBig.stop();
        turretSmall.stop();
        sweeper.setStop();
        sweeper.update();
        actionRunner.clear();
        actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.PARK, ctx));
        parkScheduled = true;
        currentState = AutoState.PARKING;
    }

    @Override
    protected void onParkWindow() {
        enqueuePark();
    }

    /**
     * 每帧检查盟友活动区守卫：闯入即中断当前动作、直奔最近安全点（不绕外车道）。
     *
     * @return 当前是否处于脱困状态；为真时调用方<b>不得</b>投递常规动作
     */
    protected final boolean updateZoneGuard() {
        Pose2d pose = RobotPosition.getInstance().getPose2d();
        long matchMs = (long) matchTime.milliseconds();
        AutoParams.AllyZone conflict = parkScheduled || !enableAllyZoneGuard || !AutoParams.useAllyZones
                ? null
                : AutoParams.firstConflictingZone(teamColor(), pose, matchMs);
        if (conflict != null && !zoneEscapeActive) {
            zoneEscapeActive = true;
            turretBig.stop();
            turretSmall.stop();
            sweeper.setStop();
            sweeper.update();
            actionRunner.clear();
            actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GO_TO_STOP_POSE,
                    ctxBuilder()
                            .stopPose(AutoParams.nearestSafePose(teamColor(), pose, matchMs))
                            .build()));
        } else if (conflict == null) {
            zoneEscapeActive = false;
        }
        return zoneEscapeActive;
    }

    @Override
    protected boolean step() {
        // ===== 盟友活动区守卫：闯入即中断当前动作、直奔最近安全点 =====
        boolean escaping = updateZoneGuard();

        if (!actionRunner.isBusy() && !escaping) {
            switch (currentState) {
                case START_SHOOT:
                    if (startShoot && shotsFired < startShots) {
                        actionRunner.add(AutoActionDispatcher.action(board(), openingShootStep(), ctx));
                        shotsFired = startShots;
                    } else {
                        currentState = AutoState.TO_EAT_POINT;
                    }
                    break;

                case TO_EAT_POINT:
                    actionRunner.add(AutoActionDispatcher.action(board(), eatPointStep(), ctx));
                    currentState = AutoState.EATING;
                    break;

                case EATING:
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.EAT, ctx));
                    currentState = AutoState.TO_SHOOT_AREA;
                    break;

                case TO_SHOOT_AREA: {
                    // 前往发射区途中抬铲（已抬起则不改变）
                    sweeper.raiseShovelIfNotUp();
                    boolean toFirst = false;
                    int mode = areaCycleMode;
                    if (mode != AREA_CYCLE_MODE_OFF) {
                        // 状态机里 cyclesDone 初始 0、每轮结束才 ++，所以当前轮次 = cyclesDone + 1
                        int currentCycle = cyclesDone + 1;
                        boolean isEven = currentCycle % 2 == 0;
                        switch (mode) {
                            case AREA_CYCLE_MODE_EVEN:
                                toFirst = isEven;
                                break;
                            case AREA_CYCLE_MODE_ODD:
                                toFirst = !isEven;
                                break;
                            case AREA_CYCLE_MODE_EVERY:
                                toFirst = isEven;
                                break;
                            default:
                                break;
                        }
                    } else if (cyclesDone >= 1 && secondCycleFirstArea) {
                        toFirst = true;
                    }
                    int targetArea = toFirst ? GoToShootAreaAction.FIRST : GoToShootAreaAction.SECOND;
                    actionRunner.add(AutoActionDispatcher.action(board(), AutoStep.GO_TO_SHOOT_AREA,
                            areaCtx(targetArea)));
                    currentState = AutoState.AIM_SHOOT;
                    break;
                }

                case AIM_SHOOT:
                    sweeper.raiseShovelIfNotUp();
                    actionRunner.add(AutoActionDispatcher.action(board(), aimShootStep(), ctx));
                    currentState = AutoState.CYCLE_END;
                    break;

                case CYCLE_END:
                    cyclesDone++;
                    if (cyclesDone >= cycles) {
                        enqueuePark();
                    } else {
                        currentState = AutoState.TO_EAT_POINT;
                    }
                    break;

                case PARKING:
                    sweeper.raiseShovelIfNotUp();
                    turretBig.updateManualStartPose();
                    turretSmall.updateManualStartPose();
                    currentState = AutoState.STOP;
                    break;

                case STOP:
                default:
                    break;
            }
        }
        return currentState == AutoState.STOP;
    }

    /** 目标发射区 + 当前球门 + 是否穿 Hive 的运行上下文。 */
    private AutoContext areaCtx(int targetArea) {
        return ctxBuilder()
                .areaIndex(targetArea)
                .goal(aimGoal())
                .throughHive(throughHiveWhenGoingToShootArea())
                .build();
    }

    @Override
    protected void addTelemetry() {
        long matchMs = (long) matchTime.milliseconds();
        telemetry.addData("Shots", shotsFired + "/" + startShots);
        telemetry.addData("Cycles done", cyclesDone + "/" + cycles);
        telemetry.addData("Active Zones", AutoParams.activeZoneNames(teamColor(), matchMs));
        telemetry.addData("Escaping", zoneEscapeActive);
    }
}
