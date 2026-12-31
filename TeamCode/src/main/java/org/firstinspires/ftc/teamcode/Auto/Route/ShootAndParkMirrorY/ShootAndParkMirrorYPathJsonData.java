package org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkMirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Collections;
import java.util.List;

/**
 * {@code PathShootAndParkMirrorY.java}（单段停靠）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类照抄生成文件 {@link PathShootAndParkMirrorY} 里 {@code route(MecanumDrive)}
 * 的 builder 调用链，点位取自 {@link PathShootAndParkMirrorY#POINTS}
 * （0 = 起点，1 = 唯一一段的终点），本类不再出现任何坐标字面量。
 *
 * <p><b>起点航向</b>：生成文件 {@code START_POSE} 的航向是 -90°（生成文件帧），经
 * {@code toFieldFrame} 的 +90° 变换后正好是 0°（红方）/ 180°（蓝方），与旧实现「把红方起点航向
 * 强制成 0°」的结果一致，因此不再强制覆写，直接用 {@code POINTS[0]}；该链同样没有
 * {@code setReversed}，起始切线 = 起点航向。
 *
 * <p>起点一般在 {@code HypParams.startPoseRedMirrorY / startPoseBlueMirrorY}，
 * 本类的路径从<b>当前位姿</b>出发构建，可与「原地发射 → 等待」后的机器人位置平滑拼接。
 */
public final class ShootAndParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** 红方起点（{@code PathShootAndParkMirrorY.POINTS[0]}，含生成文件给出的航向） */
    public static final Pose2d START_POSE = startPose();
    /** 蓝方起点 = 红方起点中心对称（位置取反、航向 +180°） */
    public static final Pose2d START_POSE_BLUE = startPoseBlue();

    /** 停靠路径轮速上限 (in/s)：单段曲线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /**
     * 生成文件该段没有 {@code waitSeconds}，本开关不产生任何停顿；
     * 保留字段只为兼容 {@code ShootAndParkMirrorYRoutes#setWaitAtSegmentEnd} 的既有调用。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private ShootAndParkMirrorYPathJsonData() {
    }

    /** 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。 */
    private static Pose2d[] p() {
        return toFieldFrame(PathShootAndParkMirrorY.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点。 */
    public static Pose2d startPose() {
        return toFieldFrame(PathShootAndParkMirrorY.POINTS[0]);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /**
     * 停靠段。
     *
     * <pre>
     *   [1] splineToSplineHeading(p[1], tan -180°)
     * </pre>
     */
    private static List<Seg> segsMirrorY() {
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, p()[1],
                        toFieldFrameAngle(Math.toRadians(-180.0))));
    }

    /** 红方 MirrorY 单段停靠路径。 */
    public static Action buildPathRed() {
        return run(PARK_MAX_VEL, segsMirrorY(), startPose());
    }

    /** 蓝方 MirrorY 单段停靠路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), startPoseBlue());
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
