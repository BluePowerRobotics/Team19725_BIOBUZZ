package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Processors.Sensors.MagnetSensor;

/**
 * 磁传感器测试程序（数字接口）。
 *
 * 通过 {@link MagnetSensor} 每帧读取一次数字口电平，实时返回是否检测到磁：
 *   Detected   1 = 检测到磁，0 = 未检测到
 *   Raw        原始数字电平（1 = 高电平，0 = 低电平）
 *   Polarity   检测到磁时对应的原始电平（detectedOnState，Dashboard 可调）
 *
 * 使用前：在 Robot Configuration 中把磁传感器配置为 Digital Device，
 *        设备名与 DEVICE_NAME 保持一致（默认 "magnet"）。
 *
 * 校准：先在“有磁 / 无磁”两种状态下观察 Raw，再在 FTC Dashboard 的
 *      MagnetSensor 分组里把 detectedOnState 设为“有磁”时读到的电平
 *      （高有效 = true，低有效 = false）。
 */
@TeleOp(name = "MagneticSensorTest", group = "Tests")
public class MagneticSensorTest extends LinearOpMode {

    /** 磁传感器在 Robot Configuration 中的设备名（改动后需重新 Init） */
    private static final String DEVICE_NAME = "magnet";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 与正式链路上 RobotPosition 持有的实例同一套读取逻辑
        MagnetSensor magnet = new MagnetSensor(hardwareMap, DEVICE_NAME);

        telemetry.addData("Device", DEVICE_NAME);
        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Calibrate MagnetSensor.detectedOnState in FTC Dashboard > Config");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            magnet.update();

            telemetry.addData("Detected", magnet.isDetected() ? 1 : 0);
            telemetry.addData("Raw", magnet.isRawHigh() ? 1 : 0);
            telemetry.addData("Polarity (detectedOnState)", MagnetSensor.detectedOnState ? 1 : 0);
            telemetry.update();
        }
    }
}
