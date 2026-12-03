package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 磁传感器（数字接口）：读取霍尔/干簧管的开关量，输出"是否检测到磁"。
 *
 * <p>挂载位置：{@code RobotPosition} 的下级（与 {@link BallCounter} 同级），
 * 由 {@code RobotPosition.update()} 每帧调用一次 {@link #update()}；
 * 硬件只在本类内采样，上层只拿布尔结果。
 *
 * <p><b>极性</b>：{@link #detectedOnState} 指定"检测到磁时的原始电平"，
 * 高有效填 true、低有效填 false。不同型号的霍尔/干簧管极性不同，
 * 首次使用请先在 {@code MagneticSensorTest} 中观察 Raw 电平再设定。
 *
 * <p><b>非阻塞</b>：{@link #update()} 只做一次数字口读取，O(1)，无循环等待。
 */
@Config
public class MagnetSensor {

    /** 检测到磁时对应的原始电平：true = 高电平有效，false = 低电平有效（Dashboard 可调） */
    public static boolean detectedOnState = true;

    private final DigitalChannel channel;

    /** 最近一次 update() 采到的原始电平（true = 高电平） */
    private boolean rawHigh = false;
    /** 最近一次 update() 的判定结果（原始电平 == {@link #detectedOnState}） */
    private boolean detected = false;

    /**
     * @param hardwareMap 硬件映射
     * @param deviceName  磁传感器数字口在机器人配置中的名称
     */
    public MagnetSensor(HardwareMap hardwareMap, String deviceName) {
        this.channel = hardwareMap.get(DigitalChannel.class, deviceName);
        this.channel.setMode(DigitalChannel.Mode.INPUT);
        // 构造阶段只配置模式、不采样电平：硬件读取只发生在 update() 链内
    }

    /**
     * 每帧调用一次：读取一次电平并按 {@link #detectedOnState} 判定。
     *
     * @return 本帧是否检测到磁
     */
    public boolean update() {
        rawHigh = channel.getState();
        detected = (rawHigh == detectedOnState);
        return detected;
    }

    /** @return 最近一次 update() 的判定结果（未调用过 update() 时为 false） */
    public boolean isDetected() {
        return detected;
    }

    /** @return 最近一次 update() 采到的原始电平（true = 高电平），用于实机校准极性 */
    public boolean isRawHigh() {
        return rawHigh;
    }
}
