package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToUnvisitedEatPointAvoidHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToUnvisitedEatPointViaHiveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToShootAreaAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.GoToStopPose;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.EatPointTracker;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * <b>动态路线 PathOnly</b> 基类：跑全功能吃球循环的<b>两段移动</b>，跳过瞄准、发射、吃球。
 *
 * <h3>每轮循环</h3>
 * <pre>
 *   前往未访问取球点（绕开 / 穿过 Hive）→ 前往计划发射区（绕开 / 穿过 Hive）→ 下一轮
 * </pre>
 * 循环 {@link #cycles} 轮后，在剩余时间到 {@link HypParams#PARK_TIME_THRESHOLD_MS} 时自适应停靠。
 *
 * <p>只实例化底盘（不建炮台 / 集球器），因此可在无发射机构的台架上单独核对路径。
 * 用的是与比赛程序<b>同一批</b>移动 Action 类，子类只声明两段行驶的 Hive 取舍。
 *
 * <p><b>移动 Action 族可换</b>：默认用全功能版（发射区行驶带三等分点改道、脱困走样条）；
 * 保守备份版由 {@link ConservativeRouteOnlyBase} 覆写 {@link #areaAction(int)} 与
 * {@link #escapeAction(Pose2d)}，换成单段直达的线性版本。
 */
@Config
public abstract class DynamicRouteOnlyBase extends LinearOpMode {

    /** 队伍颜色。 */
    protected abstract TeamColor teamColor();

    /** 程序名（遥测显示）。 */
    protected abstract String programName();

    /** 起点位姿。 */
    protected abstract Pose2d startPose();

    /** 前往取球点是否穿 Hive 底部（false = 绕开 Hive）。 */
    protected abstract boolean eatViaHive();

    /** 前往发射区是否穿 Hive 底部（false = 绕开 Hive）。 */
    protected abstract boolean areaThroughHive();

    /**
     * 前往发射区的移动 Action（{@code cycleIndex} 从 1 起，用于按轮次换区）。
     *
     * <p>默认实现为全功能版：行驶中在路径三等分点判定抬升侧、必要时改道另一发射区域，
     * 绕行 / 穿行由 {@link #areaThroughHive()} 决定。保守备份版覆写为单段直达。
     */
    protected Action areaAction(int cycleIndex) {
        return new GoToShootAreaAction(teamColor(), targetArea(cycleIndex), goalPose(), areaThroughHive());
    }

    /**
     * 盟友禁区脱困 Action（闯入禁区时清队列后直奔该安全点）。
     *
     * <p>默认实现为全功能版（样条连接）。保守备份版覆写为线性段。
     */
    protected Action escapeAction(Pose2d safePose) {
        return new GoToStopPose(teamColor(), drive, safePose);
    }

    /** 当前预瞄准球门（实时读取，与比赛程序一致）。 */
    protected Pose2d goalPose() {
        return RobotPosition.getInstance().getGoalPose();
    }

    /** 循环数（「去取球点 → 去发射区」为一轮）。 */
    public static int cycles = 2;
    /** 第二次及以后循环前往发射区时改去第一发射区域。 */
    public static boolean secondCycleFirstArea = false;
    /** 循环数驱动发射区域切换模式：0=OFF 1=EVEN 2=ODD 3=EVERY。 */
    public static int areaCycleMode = 0;

    private enum State { TO_EAT, TO_AREA, CYCLE_END, PARKING, STOP }

    /** 底盘（脱困 / 停靠 Action 需要；由 {@link #runOpMode()} 赋值）。 */
    protected MecanumDrive drive;

    private State state = State.TO_EAT;
    private int cyclesDone;
    private boolean parkScheduled;
    private boolean zoneEscapeActive;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ActionRunner actionRunner = new ActionRunner();
        Chassis chassis = new Chassis(hardwareMap, teamColor(), actionRunner, telemetry,
                startPose(), false, false);
        drive = RobotPosition.getInstance().getDrive();

        telemetry.addData("Status", "Initialized (PathOnly, dynamic routes)");
        telemetry.addData("Team", teamColor());
        telemetry.addData("Route", programName());
        telemetry.addData("Eat leg", eatViaHive() ? "via Hive" : "avoid Hive");
        telemetry.addData("Area leg", areaThroughHive() ? "via Hive" : "avoid Hive");
        telemetry.update();

        waitForStart();

        RobotStateStore.clear();
        EatPointTracker.clear();
        ElapsedTime matchTime = new ElapsedTime();

        try {
            while (opModeIsActive() && state != State.STOP) {
                RobotPosition.getInstance().update();

                long matchMs = (long) matchTime.milliseconds();
                long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

                // ===== 停靠窗口 =====
                if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                    actionRunner.clear();
                    actionRunner.add(new ParkInZoneAction(drive, teamColor(), matchTime,
                            HypParams.AUTONOMOUS_DURATION_MS, HypParams.PARK_TIME_THRESHOLD_MS));
                    parkScheduled = true;
                    state = State.PARKING;
                }

                // ===== 盟友活动区守卫（与旧 PathOnly 一致：只要启用区域就生效）=====
                Pose2d pose = RobotPosition.getInstance().getPose2d();
                AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                        ? null
                        : AutoParams.firstConflictingZone(teamColor(), pose, matchMs);
                if (conflict != null && !zoneEscapeActive) {
                    zoneEscapeActive = true;
                    actionRunner.clear();
                    actionRunner.add(escapeAction(AutoParams.nearestSafePose(teamColor(), pose, matchMs)));
                } else if (conflict == null) {
                    zoneEscapeActive = false;
                }

                if (!actionRunner.isBusy() && !zoneEscapeActive) {
                    switch (state) {
                        case TO_EAT:
                            actionRunner.add(eatViaHive()
                                    ? new GoToUnvisitedEatPointViaHiveAction(teamColor())
                                    : new GoToUnvisitedEatPointAvoidHiveAction(teamColor()));
                            state = State.TO_AREA;
                            break;

                        case TO_AREA:
                            actionRunner.add(areaAction(cyclesDone + 1));
                            state = State.CYCLE_END;
                            break;

                        case CYCLE_END:
                            cyclesDone++;
                            state = cyclesDone >= cycles ? State.PARKING : State.TO_EAT;
                            break;

                        case PARKING:
                            state = State.STOP;
                            break;

                        case STOP:
                        default:
                            break;
                    }
                }

                actionRunner.update();

                telemetry.addData("State", state);
                telemetry.addData("Cycles", cyclesDone + "/" + cycles);
                telemetry.addData("Remaining(ms)", remainingMs);
                telemetry.addData("Escaping", zoneEscapeActive);
                telemetry.addData("x", pose.position.x);
                telemetry.addData("y", pose.position.y);
                telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
                telemetry.update();

                idle();
            }
        } finally {
            RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
            chassis.stop();
            chassis.update(0, 0, 0);
        }
    }

    /** 按换区策略计算本轮目标发射区（{@code cycleIndex} 从 1 起，与旧 PathOnly 的 {@code cyclesDone + 1} 一致）。 */
    protected int targetArea(int cycleIndex) {
        boolean toFirst = false;
        int mode = areaCycleMode;
        if (mode != 0) {
            boolean isEven = cycleIndex % 2 == 0;
            switch (mode) {
                case 1:
                    toFirst = isEven;
                    break;
                case 2:
                    toFirst = !isEven;
                    break;
                case 3:
                    toFirst = isEven;
                    break;
                default:
                    break;
            }
        } else if (cycleIndex >= 2 && secondCycleFirstArea) {
            toFirst = true;
        }
        return toFirst ? FIRST_AREA : SECOND_AREA;
    }

    /** 第一发射区域序号（与 {@code GoToShootAreaAction.FIRST} 同值，避免子类被迫依赖具体 Action 类）。 */
    protected static final int FIRST_AREA = 1;
    /** 第二发射区域序号（与 {@code GoToShootAreaAction.SECOND} 同值）。 */
    protected static final int SECOND_AREA = 2;
}
