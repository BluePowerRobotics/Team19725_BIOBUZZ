package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.dashboard.config.Config;

/**
 * 自动阶段的开局选项（<b>FTC Dashboard 热调，全程不读手柄</b>）。
 *
 * <p>三项参数都是 {@code @Config public static} 字段，在 FTC Dashboard 的
 * {@code AutoStartOptions} 面板里直接改，改动即时生效：
 *
 * <ul>
 *   <li>{@link #startShoot}：自动一开始是否先发射预载，默认 {@link #DEFAULT_START_SHOOT}（{@code true}）；</li>
 *   <li>{@link #secondCycleFirstArea}：第二次及以后循环是否改去<b>第一发射区域</b>并瞄准发射，
 *       默认 {@link #DEFAULT_SECOND_CYCLE_FIRST_AREA}（{@code false}）；</li>
 *   <li>{@link #areaCycleMode}：循环数驱动的发射区域切换模式，默认
 *       {@link #AREA_CYCLE_MODE_OFF}；枚举含义见 {@link #AREA_CYCLE_MODE_EVEN} /
 *       {@link #AREA_CYCLE_MODE_ODD} / {@link #AREA_CYCLE_MODE_EVERY}。</li>
 * </ul>
 *
 * <p><b>优先级</b>：{@code areaCycleMode != OFF} 时按其逻辑；否则
 * {@code secondCycleFirstArea == true} 时按「第二次起去第一发射区域」；
 * 两者都关时默认去<b>第二发射区域</b>。
 *
 * <p><b>用法</b>：
 * <pre>
 *   AutoStartOptions.reset();                       // 可选：恢复默认值
 *   telemetry.addData("Start Shoot", AutoStartOptions.startShoot);
 *   telemetry.addData("Area Mode",
 *           AutoStartOptions.areaCycleModeName(AutoStartOptions.areaCycleMode));
 *   waitForStart();
 * </pre>
 *
 * <p>注：自动 OpMode 目前统一使用 {@code AutoOpModeBase} 的 {@code @Config} 字段；
 * 本类作为「开局选项」的公共参数层保留，供需要的程序或工具复用。
 */
@Config
public final class AutoStartOptions {

    /** 默认值：自动一开始就发射预载 */
    public static final boolean DEFAULT_START_SHOOT = true;

    /** 默认值：第二次循环仍按原逻辑选发射区域（不改去第一发射区域） */
    public static final boolean DEFAULT_SECOND_CYCLE_FIRST_AREA = false;

    /** 默认值：AREA_CYCLE_MODE 关闭 */
    public static final int DEFAULT_AREA_CYCLE_MODE = 0;

    /** AREA_CYCLE_MODE：关闭（所有循环默认去<b>第二发射区域</b>） */
    public static final int AREA_CYCLE_MODE_OFF = 0;
    /** AREA_CYCLE_MODE：偶数次循环末尾切到第一发射区域（奇数次保持第二区域） */
    public static final int AREA_CYCLE_MODE_EVEN = 1;
    /** AREA_CYCLE_MODE：奇数次循环末尾切到第一发射区域（偶数次保持第二区域） */
    public static final int AREA_CYCLE_MODE_ODD = 2;
    /** AREA_CYCLE_MODE：每次循环末尾都切（交替：第一次 SECOND → 第二次 FIRST → 第三次 SECOND...） */
    public static final int AREA_CYCLE_MODE_EVERY = 3;

    /** AREA_CYCLE_MODE 枚举总数 */
    public static final int AREA_CYCLE_MODE_COUNT = 4;

    /** 本局是否在自动一开始就发射 */
    public static boolean startShoot = DEFAULT_START_SHOOT;

    /** 本局第二次及以后循环是否改去第一发射区域 */
    public static boolean secondCycleFirstArea = DEFAULT_SECOND_CYCLE_FIRST_AREA;

    /** 本局循环数驱动发射区域切换模式（枚举值 0~3） */
    public static int areaCycleMode = DEFAULT_AREA_CYCLE_MODE;

    private AutoStartOptions() {
    }

    /** 恢复全部默认值（不会改变 Dashboard 面板里已改的值之前先调用）。 */
    public static void reset() {
        startShoot = DEFAULT_START_SHOOT;
        secondCycleFirstArea = DEFAULT_SECOND_CYCLE_FIRST_AREA;
        areaCycleMode = DEFAULT_AREA_CYCLE_MODE;
    }

    /** @return AREA_CYCLE_MODE 的人类可读名称，用于遥测 */
    public static String areaCycleModeName(int mode) {
        switch (mode) {
            case AREA_CYCLE_MODE_EVEN:  return "EVEN";
            case AREA_CYCLE_MODE_ODD:   return "ODD";
            case AREA_CYCLE_MODE_EVERY: return "EVERY";
            default:                    return "OFF";
        }
    }
}
