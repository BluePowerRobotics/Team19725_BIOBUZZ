package org.firstinspires.ftc.teamcode.Auto.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoBoard;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.AutoContext;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

/**
 * 自动阶段<b>主程序层的公共骨架</b>：所有自动 OpMode 的基类（与手动阶段的
 * {@code TeleOpMainBase} 同构——基类管硬件与生命周期，子类只描述本程序的行为）。
 *
 * <h3>基类负责</h3>
 * <ol>
 *   <li>硬件实例化：{@link Chassis}、{@link MecanumDrive}、{@link Sweeper}、两个 {@link Turret}；</li>
 *   <li>生命周期：初始化遥测 → {@link #onInit()} → {@code waitForStart()} → 清状态 → {@link #onStart()}
 *       → 主循环 → {@code finally} 收尾（存位姿、停吸球、停炮台、停底盘）；</li>
 *   <li>计时与停靠窗口：每帧算 {@link #remainingMs}，剩 {@link HypParams#PARK_TIME_THRESHOLD_MS}
 *       时调一次 {@link #onParkWindow()}；</li>
 *   <li>停靠阶段每帧把炮台拉回手动起始姿态；</li>
 *   <li>遥测：程序名 / 板块 / 队伍 / 状态 / 剩余时间 / 位姿。</li>
 * </ol>
 *
 * <h3>子类负责</h3>
 * <p>实现 {@link #teamColor()}、{@link #board()}、{@link #startPose()}、{@link #stopPose()}、
 * {@link #aimGoal()}、{@link #stateName()}、{@link #step()}，按需覆写
 * {@link #onInit()}、{@link #onStart()}、{@link #onParkWindow()}、{@link #manualFeed()}、{@link #addTelemetry()}。
 *
 * <h3>约束</h3>
 * <ul>
 *   <li><b>全程不读手柄</b>：所有可调项都是本类的 {@code @Config public static} 字段（阶段 4 起替代
 *       已删除的 {@code AutoStartOptions}），比赛时用 FTC Dashboard 热调；</li>
 *   <li>动作与路线只能经 {@code AutoActionDispatcher} / {@code AutoRoutes} 获取，子类不直接 new Action。</li>
 * </ul>
 */
@Config
public abstract class AutoOpModeBase extends LinearOpMode {

    // ==================== Dashboard 可调参数（替代原手柄选项） ====================

    /** 开局是否执行发射（原 {@code AutoStartOptions.startShoot()}）。 */
    public static boolean startShoot = true;
    /** 开局发射发数。 */
    public static int startShots = 4;
    /**
     * 是否启用盟友活动区（禁区）守卫。
     *
     * <p>默认 {@code true}：与旧程序里各家族 {@code ENABLE_ALLY_ZONE_GUARD = true} 的字面默认值一致
     * （是否真的生效还取决于 {@code AutoParams.useAllyZones}）。
     */
    public static boolean enableAllyZoneGuard = true;
    /** 是否启用 HiveDown 备用路线（7 s 未确认 HIVE 抬升侧时改用备用路线）。 */
    public static boolean enableHiveDownRoute = false;
    /** 开局 HIVE 抬升侧检测超时 (ms)。 */
    public static long hiveTagTimeoutMs = 7000;

    // ==================== 硬件与运行状态 ====================

    protected ActionRunner actionRunner;
    protected MecanumDrive drive;
    protected Chassis chassis;
    protected Sweeper sweeper;
    protected Turret turretBig;
    protected Turret turretSmall;

    /** 比赛计时器（START 时归零）。 */
    protected ElapsedTime matchTime;
    /** 运行上下文（交给 Action 调用层用）。 */
    protected AutoContext ctx;

    /** 当前剩余时间 (ms)。 */
    protected long remainingMs;
    /** 停靠是否已调度（调度后不再重复触发，且每帧复位炮台）。 */
    protected boolean parkScheduled;

    // ==================== 子类必须实现 ====================

    protected abstract TeamColor teamColor();

    protected abstract AutoBoard board();

    /** 程序短名（遥测第一行）。 */
    protected abstract String programName();

    protected abstract Pose2d startPose();

    protected abstract Pose2d stopPose();

    /** 瞄准目标点（发射落点）。 */
    protected abstract Pose2d aimGoal();

    /** 当前状态名（遥测）。 */
    protected abstract String stateName();

    /**
     * 主循环体。
     *
     * @return true 表示本程序已结束，基类跳出循环并执行收尾
     */
    protected abstract boolean step();

    // ==================== 子类可选覆写 ====================

    /** 发射是否使用手动递球机制（{@code ManualFeedShootAction}）。 */
    protected boolean manualFeed() {
        return false;
    }

    /**
     * 是否「只跑路线」（PathOnly）：为真时不实例化集球器与两个炮台，
     * {@code ctx} 里的 {@code sweeper} / {@code turrets} 为 null，
     * 步骤表因此自动退化成纯移动 Action；同时盟友禁区守卫默认关闭。
     *
     * <p>各家族的 {@code step()} 需据此跳过发射、吃球、放铲等一切非底盘指令。
     */
    protected boolean routeOnly() {
        return false;
    }

    /**
     * 是否启用盟友活动区守卫。
     *
     * <p>只跑路线的程序默认关闭（与旧 PathOnly 程序 {@code ENABLE_ALLY_ZONE_GUARD = false} 的默认一致），
     * 其余程序取 {@link #enableAllyZoneGuard}（Dashboard 可改）。
     */
    protected boolean allyZoneGuardEnabled() {
        return !routeOnly() && enableAllyZoneGuard;
    }

    /** 硬件实例化完成、{@code waitForStart()} 之前调用（打印初始化遥测）。 */
    protected void onInit() {
    }

    /** START 之后、进入主循环之前调用一次（投递开局动作）。 */
    protected void onStart() {
    }

    /**
     * 进入停靠窗口（剩余时间 &lt;= {@link HypParams#PARK_TIME_THRESHOLD_MS}）时调用一次。
     *
     * <p>默认只置位 {@link #parkScheduled}；子类应覆写以投递本程序的停靠路线。
     */
    protected void onParkWindow() {
        parkScheduled = true;
    }

    /** 追加本程序专属遥测（基类已打印通用字段）。 */
    protected void addTelemetry() {
    }

    /**
     * 本程序的停靠时间阈值 (ms)：剩余时间低于该值时进入停靠窗口。
     *
     * <p>默认 {@link HypParams#PARK_TIME_THRESHOLD_MS}（4000）；
     * PushGroundBall / TakeGroundBall 这类长路径程序覆写为
     * {@link HypParams#PARK_TIME_THRESHOLD_LONG_MS}（4500）。
     */
    protected long parkThresholdMs() {
        return HypParams.PARK_TIME_THRESHOLD_MS;
    }

    // ==================== 生命周期（final，子类不得覆写） ====================

    @Override
    public final void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor(), actionRunner, telemetry, startPose(), false, false);
        drive = RobotPosition.getInstance().getDrive();
        // 只跑路线的程序不建集球器 / 炮台：ctx 里为 null，步骤表自动退化成纯移动 Action
        sweeper = routeOnly() ? null : new Sweeper(hardwareMap, telemetry);
        turretBig = routeOnly() ? null : new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = routeOnly() ? null : new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Program", programName());
        telemetry.addData("Board", board());
        telemetry.addData("Team", teamColor());
        telemetry.addData("Start Pose", startPose());
        telemetry.addData("Start Shoot", startShoot);
        telemetry.addData("Start Shots", startShots);
        onInit();
        telemetry.update();

        waitForStart();

        RobotStateStore.clear();
        matchTime = new ElapsedTime();
        ctx = AutoContext.builder(teamColor(), drive)
                .sweeper(sweeper)
                .turrets(turretBig, turretSmall)
                .goal(aimGoal())
                .stopPose(stopPose())
                .shots(startShots)
                .manualFeed(manualFeed())
                .allyZoneGuard(allyZoneGuardEnabled())
                .matchTime(matchTime)
                .parkDurationMs(HypParams.AUTONOMOUS_DURATION_MS)
                .parkLeadMs(HypParams.PARK_TIME_THRESHOLD_MS)
                .build();

        try {
            onStart();
            while (opModeIsActive()) {
                RobotPosition.getInstance().update();
                remainingMs = HypParams.AUTONOMOUS_DURATION_MS - (long) matchTime.milliseconds();

                if (!parkScheduled && remainingMs <= parkThresholdMs()) {
                    onParkWindow();
                }

                boolean finished = step();

                actionRunner.update();

                if (parkScheduled && !routeOnly()) {
                    turretBig.updateManualStartPose();
                    turretSmall.updateManualStartPose();
                }

                Pose2d pose = RobotPosition.getInstance().getPose2d();
                telemetry.addData("State", stateName());
                telemetry.addData("Remaining(ms)", remainingMs);
                telemetry.addData("x", pose.position.x);
                telemetry.addData("y", pose.position.y);
                telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
                if (!routeOnly()) {
                    turretBig.setTelemetry();
                    turretSmall.setTelemetry();
                }
                addTelemetry();
                telemetry.update();

                if (finished) {
                    break;
                }
            }
        } finally {
            RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
            if (!routeOnly()) {
                sweeper.setStop();
                sweeper.update();
                turretBig.stop();
                turretSmall.stop();
            }
            chassis.stop();
            chassis.update(0, 0, 0);
        }
    }

    /** 供子类构造 {@link AutoContext} 的派生实例（改目标区号/停靠路线等）。 */
    protected AutoContext.Builder ctxBuilder() {
        return ctx.toBuilder();
    }
}
