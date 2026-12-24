package org.firstinspires.ftc.teamcode.OpModes.CompetitionOpmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;

/**
 * 蓝方一操练习程序：功能与 {@link TeleOpBlue} 相同（底盘驾驶 + 车头瞄准 + 吃球/吐球 +
 * 球道计数/复位），但<b>不含炮台、不使用 Limelight 与 Hub IMU</b>，定位只使用 Pinpoint 里程计。
 *
 * <p><b>主控（gamepad1）</b>
 * <ul>
 *   <li>左摇杆 → 底盘平移；右摇杆 X → 底盘旋转；按住左摇杆按键 → 请求解除功率限制（需电压足够）</li>
 *   <li>LT / RT（按住） → 车头指向球门：LT = AudienceUp，RT = AudienceDown，松开恢复常规驾驶</li>
 *   <li>X → 切换无头模式</li>
 *   <li>A（按住） → 底盘静止并放下刹车；松开后把定位重设到蓝方 ResetPose</li>
 *   <li>LB → 吃球；松开瞬间先 0.16 s 双反转退球，再 0.06 s intake 正转回正；RB → 吐出；B（按下） → 清空球道计数</li>
 * </ul>
 */
@TeleOp(name = "TeleOpBlueGP1", group = "TeleOp")
public class TeleOpBlueGP1 extends LinearOpMode {

    private Chassis chassis;
    private Sweeper sweeper;
    private ActionRunner actionRunner;

    /** 吸球长按结束后的「退球」阶段持续时长 (s)：transfer 反转、intake 反转 */
    public static double eatEndRetractSec = 0.16;
    /** 吸球长按结束后的「回正」阶段持续时长 (s)：intake 正转、transfer 停转 */
    public static double eatEndRecoverSec = 0.06;
    /** 上一帧 GP1.LB 是否按住，用于检测吸球长按结束 */
    private boolean lastEatHeld = false;
    /** 吸球结束退球/回正状态：true 时处于两阶段序列中（用截止时刻区分阶段） */
    private boolean eatEndRetractActive = false;
    /** 吸球结束退球阶段的截止时刻 (s)，基于 getRuntime() */
    private double eatEndRetractUntil = 0.0;
    /** 吸球结束回正阶段的截止时刻 (s)，基于 getRuntime() */
    private double eatEndRecoverUntil = 0.0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 初始位姿固定为蓝方重置位姿
        Pose2d initPose = HypParams.ResetPoseBlue;

        actionRunner = new ActionRunner();
        // 最后一个参数 true：仅 Pinpoint 定位（不创建 Limelight、不读 Hub IMU、不做融合）
        chassis = new Chassis(hardwareMap, TeamColor.BLUE, actionRunner, telemetry, initPose, true, true);
        sweeper = new Sweeper(hardwareMap, telemetry);

        telemetry.setMsTransmissionInterval(20);
        telemetry.addData("Mode", "GP1 Practice (Pinpoint only, no turret/limelight/imu)");
        telemetry.addData("Team Color", "BLUE");
        telemetry.addData("Init Pose Source", "ResetPoseBlue");
        telemetry.addData("Init Pose", "%.2f, %.2f, %.1f deg",
                initPose.position.x, initPose.position.y, Math.toDegrees(initPose.heading.toDouble()));
        telemetry.addData("Left Stick", "Chassis Drive");
        telemetry.addData("Left Stick Button", "Boost (release power limit, voltage permitting)");
        telemetry.addData("Right Stick X", "Chassis Rotation (disabled while aiming)");
        telemetry.addData("Left / Right Trigger", "Aim goal: LT = AudienceUp, RT = AudienceDown (hold)");
        telemetry.addData("X", "Toggle No-Head Mode");
        telemetry.addData("A", "Hold: stop + brake; release: reset pose to ResetPoseBlue");
        telemetry.addData("Left Bumper", "Sweeper Eat");
        telemetry.addData("Right Bumper", "Sweeper Output");
        telemetry.addData("B", "Reset ball count");
        telemetry.addData("Start", "Toggle shovel up / down");
        telemetry.update();
        telemetry.setMsTransmissionInterval(250);

        waitForStart();

        while (opModeIsActive()) {
            // 仅 Pinpoint：推进里程计；无 MT1/HIVE 观测
            RobotPosition.getInstance().update();

            // ======== 复位键（P1 A）：按住静止并放下刹车，松开后重设到本方 ResetPose ========
            if (gamepad1.a) {
                chassis.stop(true);
            }

            // ======== P1：底盘 ========
            // 功率限制：按住 GP1 左摇杆登记"本帧请求解除"（是否真的解除由 Chassis 按电压判定）
            chassis.setBoostRequested(gamepad1.left_stick_button);
            if (gamepad1.left_trigger > 0.5) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, HypParams.BlueAudienceUp);
            } else if (gamepad1.right_trigger > 0.5) {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, HypParams.BlueAudienceDown);
            } else {
                chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
            }

            if (gamepad1.xWasReleased()) {
                chassis.exchangeUseNoHeadMode();
            }

            if (gamepad1.aWasReleased()) {
                // 无视觉：直接回退到蓝方 ResetPose
                RobotPosition.getInstance().ResetPoseTo(HypParams.ResetPoseBlue);
            }

            // ======== P1：吃球 / 吐球（无炮台，不存在发射供球联动） ========
            // 吸球长按结束：前 eatEndRetractSec（默认 0.16 s）transfer/intake 双反转退球，
            // 随后 eatEndRecoverSec（默认 0.06 s）intake 正转回正、transfer 停转
            double now = getRuntime();
            boolean eatHeld = gamepad1.left_bumper;
            if (lastEatHeld && !eatHeld) {
                // 停止时若 transfer 正在反转，退球阶段扣减已经反转的时长，避免反转叠加把球吐出
                double alreadyReversed = sweeper.getTransferReverseElapsedSec();
                eatEndRetractActive = true;
                eatEndRetractUntil = now + Math.max(0.0, eatEndRetractSec - alreadyReversed);
                eatEndRecoverUntil = eatEndRetractUntil + eatEndRecoverSec;
            }
            lastEatHeld = eatHeld;
            if (eatEndRetractActive && now >= eatEndRecoverUntil) {
                eatEndRetractActive = false;
            }
            if (gamepad1.right_bumper) {
                eatEndRetractActive = false;   // 手动输出优先
                sweeper.setOutput();
            } else if (eatHeld) {
                eatEndRetractActive = false;   // 重新按住吸球：立即离开退球状态
                sweeper.setEat();
            } else if (eatEndRetractActive) {
                if (now < eatEndRetractUntil) {
                    sweeper.setEatEndRetract();
                } else {
                    sweeper.setEatEndRecover();
                }
            } else {
                sweeper.setStop();
            }

            // Start（按下）：切换铲子抬起 / 放下（当前为抬起则放下，否则抬起）
            if (gamepad1.startWasPressed()) {
                if (sweeper.isShovelUp()) {
                    sweeper.setShovelDown();
                } else {
                    sweeper.setShovelUp();
                }
            }

            // ======== 更新 & 遥测 ========
            if (actionRunner.isBusy()) {
                actionRunner.update();
            }
            // 球道计数方向由 Sweeper 依据本帧实际下发指令写回 RobotPosition
            sweeper.update();

            if (gamepad1.bWasPressed()) {
                RobotPosition.getInstance().resetBallCount();
            }

            telemetry.addData("Mode", "GP1 Practice (Pinpoint only)");
            telemetry.addData("useNoHeadMode", chassis.getUseNoHeadMode());
            telemetry.addData("Ball count", RobotPosition.getInstance().getBallCount());
            telemetry.addData("Pose X", "%.2f in", RobotPosition.getInstance().getX());
            telemetry.addData("Pose Y", "%.2f in", RobotPosition.getInstance().getY());
            telemetry.addData("Pose Theta", "%.2f deg", Math.toDegrees(RobotPosition.getInstance().getTheta()));
            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), RobotPosition.getInstance().getPose2d());
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }

        // stop 只登记请求，零速与刹车由 update() 下发（帧外补一次零速）
        chassis.stop();
        chassis.update(0, 0, 0);
        sweeper.setStop();
        sweeper.update();
    }
}
