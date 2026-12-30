package org.firstinspires.ftc.teamcode.Auto.OpModes.Conservative;

import com.acmerobotics.dashboard.config.Config;

/**
 * 「两轮吃球循环 + HIVE 抬升侧对齐 + y 轴镜像起点」家族基类。
 *
 * <p>= {@link RoutineMirrorYBase}（镜像起止位姿）打开对齐开关，
 * 去发射区前若与 HIVE 抬升侧不同侧，则经 Hive 底部换到正确发射区再发射。
 */
@Config
public abstract class RoutineMirrorYHiveAlignBase extends RoutineMirrorYBase {

    @Override
    protected boolean hiveAlignEnabled() {
        return true;
    }

    @Override
    protected String programName() {
        return "RoutineMirrorYHiveAlign";
    }
}
