package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ParkOnly.ParkMirrorYPathJsonData;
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
 * 红队「只停靠」自动（MirrorY 起点）—— <b>开局立即走停靠路径第 1 段，
 * 段末待机到比赛最后 3.5 s，再走最后一段</b>。
 *
 * <p>起点：{@link HypParams#startPoseRedMirrorY}；两段均来自
 * {@link ParkMirrorYPathJsonData}（第 1 段 {@code buildSeg1Red()}、
 * 最后一段 {@code buildSeg2Red()}），与 JSON {@code pathParkMirrorY} 的段序列一致。
 *
 * <p>本程序不做开局 HIVE 检测、不做自适应停靠：两段都是固定路径。
 */
@Config
@Autonomous(name = "AutoRedParkOnlyMirrorY", group = "AutoRoutine")
public class AutoRedParkOnlyMirrorY extends LinearOpMode {

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（红方） */
    private final TeamColor teamColor = TeamColor.RED;
    /** 红队镜像起点 */
    private final Pose2d startPose = ParkMirrorYPathJsonData.startPose();
    /** 红队镜像停靠位姿 */
    private final Pose2d stopPose = HypParams.StopPoseRedMirrorY;

    /** 状态：RUN_SEG1 第一段行驶中、WAIT 段末待机、PARKING 第二段（停靠）行驶中、STOP 结束 */
    private enum State { RUN_SEG1, WAIT, PARKING, STOP }
    private State state = State.RUN_SEG1;
    private boolean parkScheduled = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, false);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose (MirrorY)", startPose);
        telemetry.addData("Route", "seg1 -> wait -> park (last 3s)");
        telemetry.update();

        waitForStart();

        // MirrorY 组不做开局视觉复位：直接用 Pinpoint 里程计做全场定位
        // （起点位姿由 Chassis 构造时注入，之后由 RobotPosition.update() 每帧推进）。

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        // 开局立即走停靠路径的第 1 段；段末待机到比赛最后 3.5 s 再走最后一段
        ParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = false; // 实际程序段末不停顿
        actionRunner.add(ParkMirrorYPathJsonData.buildSeg1Red());

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // 剩 3s → 调度最后一段（停靠），会清掉未跑完的第 1 段
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                // 停靠路径最后一段（红方 MirrorY）
                ParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = false;
                actionRunner.add(ParkMirrorYPathJsonData.buildSeg2Red());
                parkScheduled = true;
                state = State.PARKING;
            }

            if (!actionRunner.isBusy()) {
                if (state == State.RUN_SEG1) {
                    // 第一段跑完 → 原地待机，等最后 3.5 s
                    state = State.WAIT;
                } else if (state == State.PARKING) {
                    state = State.STOP;
                }
            }

            actionRunner.update();

            // 停靠阶段炮台复位：停靠一旦调度，每帧都把炮台拉回手动起始姿态
            if (parkScheduled) {
                turretBig.updateManualStartPose();
                turretSmall.updateManualStartPose();
            }

            Pose2d pose = RobotPosition.getInstance().getPose2d();
            telemetry.addData("State", state);
            telemetry.addData("Remaining(ms)", remainingMs);
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading(deg)", Math.toDegrees(pose.heading.toDouble()));
            turretBig.setTelemetry();
            turretSmall.setTelemetry();
            telemetry.update();
        }

        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());

        sweeper.setStop();
        sweeper.update();
        turretBig.stop();
        turretSmall.stop();
        chassis.stop();
        chassis.update(0, 0, 0);
    }
}
