package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.List;

/**
 * {@code pathParkAfterHiveDown.java}（<b>HIVE 下方发射后的专用停车路线</b>）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类照抄生成文件 {@code pathParkAfterHiveDown.java} 里
 * {@code route(MecanumDrive)} 的 builder 调用链，点位取自
 * {@link pathParkAfterHiveDown_waypoints#points}（0 = 起点，1 = 第 1 段终点，2 = 第 2 段终点），
 * 不再出现任何坐标字面量。
 *
 * <p><b>用途</b>：开局 7 s 未检测到 HIVE 时走 {@link HiveDownPathJsonData#buildFirstSegRed()} 下到
 * HIVE 下方并发射，之后用本路线回自家角落停靠（2 段、不含掉头）。
 *
 * <p><b>起点</b>：位置取生成文件 {@code points[0]} 经 {@link #toFieldFrame} 换算后的坐标，
 * 航向固定 {@link #START_HEADING_RAD}（红方 180°，即 {@link HiveDownPathJsonData} 的终点航向，
 * 蓝方沿中心对称取 0°），保证与上一条路线的终点位姿无缝衔接。
 */
public final class ParkAfterHiveDownPathJsonData extends RoutinePathDataBase {

    /** MirrorY 组红方起点航向 (rad)：180°（= HiveDown 终点航向）；蓝方沿中心对称取 0°。 */
    private static final double START_HEADING_RAD = Math.PI;

    /** 红方起点（points[0] 位置 + 航向 180°） */
    public static final Pose2d START_POSE = startPose();
    /** 蓝方起点 = 红方起点中心对称（位置取反、航向 0°） */
    public static final Pose2d START_POSE_BLUE = startPoseBlue();

    /** 停车路线轮速上限 (in/s)：横跨半场的长路径，走长路径档 */
    private static final double PARK_AFTER_HIVE_DOWN_MAX_VEL = LONG_PATH_MAX_VEL;

    /** 生成文件该段无 {@code waitSeconds}，此开关仅为与兄弟类对齐；设 true 也无实际停顿。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private ParkAfterHiveDownPathJsonData() {
    }

    /** 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。 */
    private static Pose2d[] p() {
        return toFieldFrame(new pathParkAfterHiveDown_waypoints().points);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（航向固定 {@link #START_HEADING_RAD}）。 */
    public static Pose2d startPose() {
        Pose2d p = toFieldFrame(new pathParkAfterHiveDown_waypoints().points[0]);
        return new Pose2d(p.position.x, p.position.y, START_HEADING_RAD);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称，航向随之为 0°）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /**
     * 停车段（红方）。
     *
     * <pre>
     *   [1] splineTo(p[1], tan 90°)                                              // Tangent 模式
     *   [2] splineToSplineHeading(p[2], tan 110°)                                 // Spline 模式
     * </pre>
     */
    private static List<Seg> segsParkAfterHiveDown() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, p[1], toFieldFrameAngle(Math.toRadians(90.0))),
                Seg.splineTo(HeadingMode.SPLINE, p[2], toFieldFrameAngle(Math.toRadians(110.0))));
    }

    /** 红方 HIVE 下方发射后的停车路径（2 段，不含掉头）。 */
    public static Action buildPathRed() {
        return run(PARK_AFTER_HIVE_DOWN_MAX_VEL, segsParkAfterHiveDown(), startPose());
    }

    /** 蓝方 HIVE 下方发射后的停车路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(PARK_AFTER_HIVE_DOWN_MAX_VEL, PathEngine.mirror(segsParkAfterHiveDown()), startPoseBlue());
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
