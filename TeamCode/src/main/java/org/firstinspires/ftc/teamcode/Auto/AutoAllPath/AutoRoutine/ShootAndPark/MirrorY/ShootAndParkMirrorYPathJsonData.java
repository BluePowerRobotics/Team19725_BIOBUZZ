package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Collections;
import java.util.List;

/**
 * 由 {@code Auto/AutoAllPath/AutoRoutine/ShootAndPark/MirrorY/pathShootAndParkMirrorY.pp.json}
 * 导出的单段停靠路径数据。
 *
 * <p>坐标换算、蓝方中心对称与轨迹构建继承自 {@link RoutinePathDataBase}；本类只声明 JSON
 * 那条 line 对应的 {@link Seg}（{@code splineTo / spline / reversed}），由 {@link PathEngine}
 * 直译成 Road Runner 的 {@code splineToSplineHeading} 调用。
 *
 * <p>起点一般在 {@code HypParams.startPoseRedMirrorY / startPoseBlueMirrorY}，
 * 本类的路径从<b>当前位姿</b>出发构建，可与「原地发射 → 等待」后的机器人位置平滑拼接。
 */
public final class ShootAndParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** JSON 设计起点：Pedro(62, 132.18031496, 90°) */
    /** 红方起点：JSON startPoint (62, 132.18031496)；MirrorY 系列起始航向固定为 0 rad（-90° 经 pedro() 换算）。 */
    public static final Pose2d START_POSE = pedro(62, 132.18031496, -90);
    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** line[0] 终点（停靠点）：Pedro(8.84, 118, 0°) */
    private static final Pose2d PARK_END_POSE = pedro(8.84, 118, 0);

    /** 停靠路径轮速上限 (in/s)：单段曲线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /** JSON line[0].waitAfterMs = 0，此开关仅为与兄弟类对齐；设 true 也无实际停顿。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private ShootAndParkMirrorYPathJsonData() {
    }

    /**
     * line[0]：停靠段（Pedro → RR）。
     *
     * <pre>
     *   splineTo / spline ：end(8.84, 118) h=0°，切线 -180°，reversed，waitAfter 0
     * </pre>
     */
    private static List<Seg> segsMirrorY() {
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, PARK_END_POSE, pedroAngle(-180)).reversed());
    }

    /** 红方 MirrorY 单段停靠路径。 */
    public static Action buildPathRed() {
        return run(PARK_MAX_VEL, segsMirrorY(), START_POSE);
    }

    /** 蓝方 MirrorY 单段停靠路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), START_POSE_BLUE);
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
