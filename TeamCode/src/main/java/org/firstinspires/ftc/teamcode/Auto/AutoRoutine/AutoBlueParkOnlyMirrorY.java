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
 * 蓝队「只停靠」自动（MirrorY 起点）—— <b>原地待机到剩 3 s，然后按 pathParkMirrorY.pp.json
 * 红方路径的中心对称版本停靠</b>。
 *
 * <p>起点：{@link HypParams#startPoseBlueMirrorY}（(63.18, 12, π)）；
 * 路径来源：{@link ParkMirrorYPathJsonData#buildPathBlueMirrorY()}
 * （Pedro pathParkMirrorY.pp.json 做中心对称 → Road Runner 场坐标）。
 */
@Config
@Autonomous(name = "AutoBlueParkOnlyMirrorY", group = "AutoRoutine")
public class AutoBlueParkOnlyMirrorY extends LinearOpMode {

    private ActionRunner actionRunner;
    private MecanumDrive drive;
    private Chassis chassis;
    private Sweeper sweeper;
    private Turret turretBig;
    private Turret turretSmall;

    /** 队伍颜色（蓝方） */
    private final TeamColor teamColor = TeamColor.BLUE;
    /** 蓝队镜像起点 */
    private final Pose2d startPose = ParkMirrorYPathJsonData.START_POSE_BLUE;
    /** 蓝队镜像停靠位姿（仅作备用参考，实际走 JSON 路径） */
    private final Pose2d stopPose = HypParams.StopPoseBlueMirrorY;

    /** 状态：IDLE 待机、PARKING 停靠、STOP 结束 */
    private enum State { IDLE, PARKING, STOP }
    private State state = State.IDLE;
    private boolean parkScheduled = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, false, true);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turretBig = new Turret(hardwareMap, telemetry, Turret.Side.BIG);
        turretSmall = new Turret(hardwareMap, telemetry, Turret.Side.SMALL);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Team", teamColor);
        telemetry.addData("Start Pose (MirrorY)", startPose);
        telemetry.addData("Route", "idle -> park (last 3s)");
        telemetry.update();

        waitForStart();

        // MirrorY 组不做开局视觉复位：直接用 Pinpoint 里程计做全场定位

        RobotStateStore.clear();
        ElapsedTime matchTime = new ElapsedTime();

        while (opModeIsActive() && state != State.STOP) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            // 剩 3s → 调度停靠
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                turretBig.stop();
                turretSmall.stop();
                sweeper.setStop();
                sweeper.update();
                actionRunner.clear();
                // 按 pathParkMirrorY.pp.json 的蓝方中心对称路径停靠
                ParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = false; // 实际程序终点不停顿
                actionRunner.add(ParkMirrorYPathJsonData.buildPathBlueMirrorY());
                parkScheduled = true;
                state = State.PARKING;
            }

            if (!actionRunner.isBusy()) {
                if (state == State.PARKING) {
                    state = State.STOP;
                }
            }

            actionRunner.update();

            // 停靠阶段炮台复位
            if (parkScheduled) {
                turretBig.updateStow();
                turretSmall.updateStow();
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
