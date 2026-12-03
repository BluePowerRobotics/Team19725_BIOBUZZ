package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Processors.Sensors.MagnetSensor;

/**
 * 磁传感器测试程序（数字接口）。
 *
 * <p>使用与正式链路完全相同的 {@link MagnetSensor}（由 {@code RobotPosition.update()} 每帧推进），
 * 这里直接实例化并每帧调用一次 {@code update()}：
 * <ul>
 *   <li>Detected：判定结果（1 = 检测到磁，0 = 未检测到）</li>
 *   <li>Raw：原始数字电平（1 = 高电平，0 = 低电平）</li>
 *   <li>Polarity：检测到磁时对应的原始电平（{@code MagnetSensor.detectedOnState}，Dashboard 可调）</li>
 * </ul>
 *
 * <p>使用前：在 Robot Configuration 中把磁传感器配置为 Digital Device，
 * 设备名与 {@link #DEVICE_NAME} 保持一致（默认 "magnet"）。
 *
 * <p>校准：先在"有磁 / 无磁"两种状态下观察 Raw，再把 Dashboard 中
 * {@code MagnetSensor} 分组的 detectedOnState 设为"有磁"时读到的电平
 * （高有效 = true，低有效 = false）。
 */
@TeleOp(name = "MagneticSensorTest", group = "Tests")
public class MagneticSensorTest extends LinearOpMode {

    /** 磁传感器在 Robot Configuration 中的设备名（改动后需重新 Init） */
    private static final String DEVICE_NAME = "magnet";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MagnetSensor magnet = new MagnetSensor(hardwareMap, DEVICE_NAME);

        telemetry.addData("Device", DEVICE_NAME);
        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Calibrate MagnetSensor.detectedOnState in FTC Dashboard");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 每帧一次采样，与正式链路（RobotPosition.update）一致
            boolean detected = magnet.update();

            telemetry.addData("Detected", detected ? 1 : 0);
            telemetry.addData("Raw", magnet.isRawHigh() ? 1 : 0);
            telemetry.addData("Polarity (detectedOnState)",
                    MagnetSensor.detectedOnState ? 1 : 0);
            telemetry.update();
        }
    }
}
