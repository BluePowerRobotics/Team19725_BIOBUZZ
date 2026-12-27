package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.DashboardFieldPublisher;

/**
 * 底盘补偿调参工具（纯 Pinpoint 定位，只初始化底盘）。
 *
 * <p>用途：像 Road Runner 的 LocalizationTest 一样用手柄自由驾驶底盘，
 * 同时在 Dashboard Field 上看 Pinpoint 位姿/轨迹、在 Telemetry 上看位姿与补偿状态，
 * 用于现场微调 {@link org.firstinspires.ftc.teamcode.Controllers.Chassis.ChassisCompensation}
 * 的 trim / 低频漂移 / 平移航向保持 / 松杆回正 / 平移位置保持参数。
 * 测试日志可在 Dashboard → Logging 导出后，用
 * {@code tools/tuning/score_chassis_compensation.py} 自动评分。
 *
 * <p>本 OpMode 用 {@code isTeleOp=true} 创建 {@link Chassis}，因此：
 * <ul>
 *   <li>手动驾驶路径启用 {@code ChassisCompensation}（五块补偿的开关与参数在
 *       Dashboard → Config → {@code ChassisCompensation} 中实时调整）；</li>
 *   <li>启用 TeleOp profile 与手动补偿；本调参 OpMode 不创建电压闸门、不读电压，
 *       底盘指令系数由 {@link #drivePowerScale} 在 Config 中固定设置（默认 0.4，
 *       与正式 TeleOp 未按 L3 时的 {@code Chassis.LimitedPowerScale} 一致；设 1.0 即不限速），
 *       作用位置与正式 TeleOp 的受限系数相同，便于复现限速下的补偿行为。</li>
 * </ul>
 * 只创建底盘（Pinpoint 定位，不创建 Limelight / 不访问 Hub IMU / 无 shooter、intake、turret）。
 *
 * <p>操作：
 * <ul>
 *   <li>左摇杆平移，右摇杆 X 旋转；</li>
 *   <li>A：位置与航向重置到 {@link #startX}/{@link #startY}/{@link #startHeadingDeg}，
 *       并清空 Dashboard 轨迹；</li>
 *   <li>X：切换有头 / 无头驾驶（也可在 Dashboard 改 {@link #useNoHeadMode}）。</li>
 * </ul>
 *
 * <p>Dashboard 显示：
 * <ul>
 *   <li>Field 视图：位姿与灰色轨迹由 {@link RobotPosition#update()} 内部自动发布；</li>
 *   <li>Telemetry 视图：位姿、速度、功率限制快照与补偿状态（{@link Chassis#telemetry()}）。</li>
 * </ul>
 *
 * <p>注意：{@link #blueTeam} 只在 Init 构造 Chassis 时读取一次，运行中修改需重新初始化。
 * 所有参数都在 Dashboard → Config → {@code ChassisCompensationTuner} 中可调。
 */
@Config
@Disabled
@TeleOp(name = "ChassisCompTuner", group = "Tuning")
public class ChassisCompensationTuner extends LinearOpMode {

    // ==================== Dashboard 可调参数 ====================

    /** 初始位姿 X（英寸，场上坐标系）；A 键也重置到这里 */
    public static double startX = 0.0;
    /** 初始位姿 Y（英寸，场上坐标系）；A 键也重置到这里 */
    public static double startY = 0.0;
    /** 初始航向（度）；A 键也重置到这里 */
    public static double startHeadingDeg = 0.0;

    /** 队伍颜色（仅无头驾驶朝向与球门参考用；Init 时读取一次，运行中修改需重启 OpMode） */
    public static boolean blueTeam = false;

    /** 无头驾驶开关（运行中可由 X 键切换，也可在 Dashboard 修改） */
    public static boolean useNoHeadMode = false;

    /**
     * 手动驾驶限速系数（0~1，1=不限速，默认 0.4 与正式 TeleOp 未按 L3 时一致）。
     * 由 {@link Chassis#setFixedPowerScale(double)} 每帧写入，运行中在 Dashboard 修改即时生效；
     * 与正式 TeleOp 的受限系数作用位置相同，会同时缩放速度指令与补偿输出。
     */
    public static double drivePowerScale = 0.4;

    // ==================== 运行期成员 ====================

    private Chassis chassis;
    private ActionRunner actionRunner;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        actionRunner = new ActionRunner();
        TeamColor teamColor = blueTeam ? TeamColor.BLUE : TeamColor.RED;
        Pose2d startPose = new Pose2d(startX, startY, Math.toRadians(startHeadingDeg));
        // isTeleOp=true：启用补偿 + TeleOp profile；pinpointOnly=true：纯 Pinpoint，不建视觉；
        // enablePowerLimit=false：不创建电压闸门、不读电压；限速由 Config 的 drivePowerScale 固定设置
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose, true, true, false);
        chassis.setUseNoHeadMode(useNoHeadMode);
        chassis.setFixedPowerScale(sanitizedDrivePowerScale());

        telemetry.addData("ChassisCompTuner", "Pinpoint only, manual compensation enabled");
        telemetry.addData("Start pose", "x=%.2f y=%.2f h=%.1f deg", startX, startY, startHeadingDeg);
        telemetry.addData("Controls", "LS translate / RS-X rotate | A reset | X no-head | power scale in Config");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                resetPoseToStart();
            }
            if (gamepad1.xWasPressed()) {
                useNoHeadMode = !useNoHeadMode;
            }

            chassis.setUseNoHeadMode(useNoHeadMode);
            chassis.setFixedPowerScale(sanitizedDrivePowerScale());

            // 先推进定位（纯 Pinpoint），再用手柄输入更新手动底盘 + 补偿
            Pose2d pose = RobotPosition.getInstance().update();
            chassis.update(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);

            // 位姿（Telemetry 页；Field 页由 RobotPosition.update 自动发布）
            telemetry.addData("Pose x (in)", "%.2f", pose.position.x);
            telemetry.addData("Pose y (in)", "%.2f", pose.position.y);
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading.toDouble()));
            telemetry.addData("No-head mode", useNoHeadMode);

            // 四电机功率、Vx/Vy/Omega、补偿状态（trim / drift / heading / release / 平移位置保持）；
            // 本 OpMode 无电压闸门
            chassis.telemetry();
            telemetry.update();
        }

        // 退出时主动零速并放下刹车，避免保持最后一帧功率
        chassis.stop(true);
        chassis.update(0, 0, 0);
    }

    /** 把 Pinpoint 位姿重置到配置的起点，并清空 Dashboard 轨迹 */
    private void resetPoseToStart() {
        Pose2d pose = new Pose2d(startX, startY, Math.toRadians(startHeadingDeg));
        RobotPosition.getInstance().ResetPoseTo(pose);
        DashboardFieldPublisher.reset();
    }

    /** 将 Dashboard 配置的限速系数钳位到 [0,1]；NaN 视为不限速（1.0） */
    private static double sanitizedDrivePowerScale() {
        if (Double.isNaN(drivePowerScale)) {
            return 1.0;
        }
        return Math.max(0.0, Math.min(1.0, drivePowerScale));
    }
}
