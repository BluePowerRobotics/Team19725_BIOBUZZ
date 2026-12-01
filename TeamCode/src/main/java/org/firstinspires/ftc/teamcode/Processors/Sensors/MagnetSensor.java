package org.firstinspires.ftc.teamcode.Processors.Sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 磁传感器（霍尔开关 / 磁限位）：把数字口电平封装成"磁铁是否到位"的布尔开关量。
 *
 * <p><b>用途</b>：炮台平转机构转到磁铁标记位置时触发，用于标定炮台的绝对平转角。
 * 上级 {@code RobotPosition} 每帧调用一次 {@link #update()}，拿到布尔值后向上上传；
 * 本类不主动调用任何上层对象。
 *
 * <p><b>电平约定</b>：{@link DigitalChannel#getState()} 返回 true 表示高电平。
 * 霍尔开关的"检测到磁铁"可能是低电平有效，可通过 {@link #invert} 切换
 * （FTC Dashboard 可调，也便于实机确认极性）。
 *
 * <p><b>层级</b>：RobotPosition → MagnetSensor（叶子），不创建 / 不更新任何下属。
 */
@Config
public class MagnetSensor {

    /** 是否反相：true 表示低电平判定为"检测到磁铁" */
    public static boolean invert = false;

    private final DigitalChannel channel;

    /** 最近一次 update() 的判定结果 */
    private boolean triggered = false;

    /**
     * 使用默认极性创建磁传感器
     *
     * @param hardwareMap 硬件映射表
     * @param deviceName  数字口在配置中的设备名
     */
    public MagnetSensor(HardwareMap hardwareMap, String deviceName) {
        this(hardwareMap.get(DigitalChannel.class, deviceName));
    }

    /**
     * 直接注入已获取的数字口（便于测试）
     *
     * @param channel 数字输入通道
     */
    public MagnetSensor(DigitalChannel channel) {
        this.channel = channel;
        this.channel.setMode(DigitalChannel.Mode.INPUT);
    }

    /**
     * 采样一次电平并返回本帧判定结果。
     * 每帧只应被上级（RobotPosition）调用一次；上级拿到返回值即可，无需再读其他 getter。
     *
     * @return 本帧是否检测到磁铁
     */
    public boolean update() {
        boolean high = channel.getState();
        triggered = invert ? !high : high;
        return triggered;
    }

    /** @return 最近一次 update() 的判定结果（不读硬件） */
    public boolean isTriggered() {
        return triggered;
    }
}
