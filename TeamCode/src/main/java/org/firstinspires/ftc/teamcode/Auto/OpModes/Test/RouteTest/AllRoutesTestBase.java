package org.firstinspires.ftc.teamcode.Auto.OpModes.Test.RouteTest;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

import java.util.Locale;

/**
 * <b>固定路径链连续测试（非比赛程序）</b>：从选定起点开始，按
 * {@link RouteTestChains#ALL} 的顺序把 9 条固定路径连续跑完；两条链之间不是位姿复位，
 * 而是<b>沿直线平移</b>从上一链终点到下一链起点，用于观察/检查干涉。
 *
 * <h3>与 Auto 框架的衔接</h3>
 * <ul>
 *   <li>每段路线都经 {@link AutoRoutes#route} 现取 → 改 {@code path*.java} / {@code *PathJsonData} /
 *       {@code PathEngine} / {@code useGeneratedFrameAsIs} / 蓝方镜像都会自动生效；</li>
 *   <li>每条链的起点取 {@link AutoRoutes#startPose}（= 该组 {@code startPose()} / {@code startPoseBlue()}）；</li>
 *   <li>只跑路线：只建 {@link Chassis}（底盘 + 融合定位 + 轨迹限速档），不建炮台/集球器，不发球不出铲；</li>
 *   <li>Action 在「上一条跑完」的那一刻才构建（与生产程序「状态机空闲时 add」一致）；
 *       两链之间的切换段用 `strafeToLinearHeading`（平移走直线，航向线性插值到下一链起点）；</li>
 *   <li>链顺序见 {@link RouteTestChains}：切换总距离 352.6 in，最小 Hive 间隙 16.7 in
 *       （> 机器人对角半长 12.28 in，任何姿态都不碰 Hive）。</li>
 * </ul>
 *
 * <p>遥测的 {@code stage} 字段显示当前处于「TEST（测试一条链）」还是「SWITCH（链间直线切换）」。
 */
@Config
public abstract class AllRoutesTestBase extends LinearOpMode {

    // ==================== Dashboard 可调 ====================

    /** 起始链序号 0..8（对应 {@link RouteTestChains#ALL}） */
    public static int START_CHAIN = 0;
    /** 结束链序号（含）0..8 */
    public static int END_CHAIN = 8;
    /** 跑完最后一条后是否回到 START_CHAIN 重跑（同样用直线切换） */
    public static boolean LOOP_FOREVER = false;
    /** 单条测试链超时 (s)：超过则清空队列并结束测试 */
    public static double CHAIN_TIMEOUT_S = 30.0;
    /** 链间直线切换超时 (s) */
    public static double SWITCH_TIMEOUT_S = 20.0;
    /** 整次测试超时 (s) */
    public static double TOTAL_TIMEOUT_S = 300.0;

    /** 队伍颜色（红 / 蓝）。 */
    protected abstract TeamColor teamColor();

    /** 遥测标题。 */
    protected abstract String programTitle();

    private enum Phase { TEST, SWITCH, DONE }

    @Override
    public final void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        final TeamColor team = teamColor();
        final RouteTestChains.Chain[] chains = RouteTestChains.ALL;
        final int first = clampChain(START_CHAIN, 0, chains.length - 1);
        final Pose2d initPose = chains[first].startPose(team);

        // 自动程序同款：融合定位 + 自动轨迹限速档；只建底盘
        final ActionRunner actionRunner = new ActionRunner();
        final Chassis chassis = new Chassis(hardwareMap, team, actionRunner, telemetry,
                initPose, false, false);
        final MecanumDrive drive = RobotPosition.getInstance().getDrive();

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("== " + programTitle() + " ==");
            telemetry.addData("Team", team);
            telemetry.addData("START_CHAIN", first);
            telemetry.addData("END_CHAIN", clampChain(END_CHAIN, first, chains.length - 1));
            telemetry.addLine("chains (已按切换距离 + Hive 间隙排序; keys = 真实程序 RouteKey 顺序):");
            for (int i = 0; i < chains.length; i++) {
                telemetry.addLine(String.format(Locale.US, " [%d] %-28s start %s",
                        i, chains[i].name, fmt(chains[i].startPose(team))));
            }
            telemetry.update();
            sleep(30);
        }
        if (isStopRequested()) {
            return;
        }

        final int last = clampChain(END_CHAIN, first, chains.length - 1);
        RobotStateStore.clear();

        final ElapsedTime total = new ElapsedTime();
        final ElapsedTime phaseClock = new ElapsedTime();

        int ci = first;
        int ki = 0;
        Phase phase = Phase.TEST;
        String note = "";
        phaseClock.reset();

        try {
            while (opModeIsActive()) {
                RobotPosition.getInstance().update();
                Pose2d pose = RobotPosition.getInstance().getPose2d();

                if (total.milliseconds() > TOTAL_TIMEOUT_S * 1000.0) {
                    note = "TOTAL TIMEOUT";
                    break;
                }

                switch (phase) {
                    case TEST: {
                        if (!actionRunner.isBusy()) {
                            if (ki < chains[ci].keys.length) {
                                // 与生产程序一致：上一条行动作完成时才构建下一条（用当时位姿）
                                actionRunner.add(AutoRoutes.route(chains[ci].keys[ki], team));
                                ki++;
                            } else {
                                // 一条链跑完 → 去下一条链（或结束/循环）
                                int nxt = ci + 1;
                                if (nxt > last) {
                                    if (LOOP_FOREVER) {
                                        nxt = first;
                                    } else {
                                        phase = Phase.DONE;
                                        break;
                                    }
                                }
                                ci = nxt;
                                ki = 0;
                                // 沿直线从当前位姿平移到下一条链的设计起点
                                Pose2d target = chains[ci].startPose(team);
                                actionRunner.add(straightMove(drive, pose, target));
                                phaseClock.reset();
                                phase = Phase.SWITCH;
                            }
                        } else if (phaseClock.milliseconds() > CHAIN_TIMEOUT_S * 1000.0) {
                            note = "CHAIN TIMEOUT";
                            actionRunner.clear();
                            phase = Phase.DONE;
                        }
                        break;
                    }
                    case SWITCH: {
                        if (!actionRunner.isBusy()) {
                            phase = Phase.TEST;
                            phaseClock.reset();
                        } else if (phaseClock.milliseconds() > SWITCH_TIMEOUT_S * 1000.0) {
                            note = "SWITCH TIMEOUT";
                            actionRunner.clear();
                            phase = Phase.DONE;
                        }
                        break;
                    }
                    case DONE:
                    default:
                        break;
                }

                if (phase == Phase.DONE) {
                    break;
                }

                actionRunner.update();

                int keyIdx = Math.min(ki, chains[ci].keys.length - 1);
                telemetry.addData("stage", stageText(phase));
                telemetry.addData("chain", String.format(Locale.US, "[%d/%d] %s", ci, last,
                        chains[ci].name));
                telemetry.addData("key", String.format(Locale.US, "%d/%d %s",
                        Math.min(ki, chains[ci].keys.length), chains[ci].keys.length,
                        chains[ci].keys[Math.max(0, keyIdx)]));
                telemetry.addData("elapsed(s)", String.format(Locale.US, "%.1f", total.seconds()));
                telemetry.addData("pose", fmt(pose));
                telemetry.addData("nextChainStart", fmt(chains[ci].startPose(team)));
                telemetry.addData("note", note);
                telemetry.update();
            }
        } finally {
            actionRunner.clear();
            RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
            chassis.stop();
            chassis.update(0, 0, 0);
        }
    }

    /** 链间直线切换：位置走直线（平移），航向线性插值到目标航向。 */
    private static Action straightMove(MecanumDrive drive, Pose2d from, Pose2d to) {
        return drive.actionBuilder(from)
                .strafeToLinearHeading(to.position, to.heading.toDouble())
                .build();
    }

    private static String stageText(Phase phase) {
        switch (phase) {
            case TEST:
                return "TEST（测试）";
            case SWITCH:
                return "SWITCH（切换）";
            default:
                return "DONE";
        }
    }

    private static int clampChain(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static String fmt(Pose2d p) {
        return String.format(Locale.US, "(%.2f, %.2f, %.1f°)",
                p.position.x, p.position.y, Math.toDegrees(p.heading.toDouble()));
    }
}
