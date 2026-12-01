package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 数字磁传感器（霍尔 / 干簧管）：把数字口电平封装成一个实时布尔开关量。
 *
 * <p><b>职责</b>：只负责读取数字口并给出“是否检测到磁”的判定，
 * 不参与任何控制逻辑，也不做去抖以外的处理。
 *
 * <p><b>极性</b>：不同磁传感器在“有磁 / 无磁”时输出的电平可能相反，
 * 由 {@link #detectedOnState} 指定“检测到磁”对应的原始电平：
 * <ul>
 *   <li>{@code true}：高电平表示检测到磁（默认）；</li>
 *   <li>{@code false}：低电平表示检测到磁。</li>
 * </ul>
 * 实机使用前应先用遥测观察 {@link #isRawHigh()} 在“有磁 / 无磁”两种状态下的取值，
 * 再在 FTC Dashboard 的 {@code MagnetSensor} 分组里校准该参数。
 *
 * <p><b>非阻塞</b>：{@link #update()} 每帧 O(1)，只读一次数字口，无循环与等待。
 * 硬件只在 update() 内采样，构造阶段不读电平（与球道计数、光电门一致的约定）。
 */
@Config
public class MagnetSensor {

    /** 检测到磁时对应的原始电平：true = 高电平有效，false = 低电平有效（Dashboard 可调） */
    public static boolean detectedOnState = true;

    /** 磁传感器所接的数字口 */
    private final DigitalChannel channel;

    /** 最近一次 update() 采到的原始电平（true = 高电平） */
    private boolean rawHigh;

    /** 最近一次 update() 的“是否检测到磁”判定 */
    private boolean detected;

    /**
     * 按设备名创建磁传感器（硬件读取全部在本类内部完成）。
     *
     * @param hardwareMap 硬件映射
     * @param deviceName  磁传感器在机器人配置中的数字设备名
     */
    public MagnetSensor(HardwareMap hardwareMap, String deviceName) {
        this(hardwareMap.get(DigitalChannel.class, deviceName));
    }

    /**
     * 使用已获取的数字口创建磁传感器，供测试程序注入使用。
     *
     * @param channel 磁传感器所在数字口（本类内部负责设成输入并每帧读取）
     */
    public MagnetSensor(DigitalChannel channel) {
        this.channel = channel;
        channel.setMode(DigitalChannel.Mode.INPUT);
        // 初始化阶段只保存下级引用，不采样电平；
        // 数字口 → MagnetSensor 的更新只发生在 update() 链内
        this.rawHigh = false;
        this.detected = false;
    }

    /**
     * 每帧调用一次：采样数字口电平并更新判定。
     *
     * @return 本帧是否检测到磁
     */
    public boolean update() {
        rawHigh = channel.getState();
        detected = (rawHigh == detectedOnState);
        return detected;
    }

    /** @return 最近一次 update() 的判定结果（尚未 update 过时为 false） */
    public boolean isDetected() {
        return detected;
    }

    /** @return 最近一次 update() 的原始电平（true = 高电平），用于校准 {@link #detectedOnState} */
    public boolean isRawHigh() {
        return rawHigh;
    }
}
