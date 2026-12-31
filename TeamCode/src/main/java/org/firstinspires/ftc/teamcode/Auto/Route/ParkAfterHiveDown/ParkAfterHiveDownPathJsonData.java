package org.firstinspires.ftc.teamcode.Auto.Route.ParkAfterHiveDown;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.HiveDownPathJsonData;

/**
 * {@code PathParkAfterHiveDown.java}（<b>HIVE 下方发射后的专用停车路线</b>）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类照抄生成文件 {@link PathParkAfterHiveDown} 里
 * {@code route(MecanumDrive)} 的 builder 调用链，点位取自
 * {@link PathParkAfterHiveDown#POINTS}（0 = 起点，1 / 2 / 3 = 三段终点），
 * 本类不再出现任何坐标字面量；生成文件无 {@code waitSeconds}、无 {@code turnTo}。
 *
 * <p><b>用途</b>：开局 7 s 未检测到 HIVE 时走 {@link HiveDownPathJsonData#buildFirstSegRed()} 下到
 * HIVE 下方并发射，之后用本路线回自家角落停靠（3 段）。
 *
 * <p><b>起点（接缝）</b>：<b>由 {@link HiveDownPathJsonData} 的终点派生</b>
 * （{@link HiveDownPathJsonData#hiveDownEndRed()} / {@link HiveDownPathJsonData#hiveDownEndBlue()}），
 * 保证两条路线零间隙。新生成文件里本类自己的 {@code START_POSE} 是
 * {@code (-32.75,-55.82,90°)}，与 {@code PathHiveDown} 的末点 {@code (-32.745869,-55.816756,90°)}
 * 相差 &lt; 0.01 in（同一点的四舍五入），航向也一致，两侧数值已经对齐。
 */
public final class ParkAfterHiveDownPathJsonData extends RoutinePathDataBase {

    /** 停车路线轮速上限 (in/s)：横跨半场的长路径，走长路径档 */
    private static final double PARK_AFTER_HIVE_DOWN_MAX_VEL = LONG_PATH_MAX_VEL;

    /**
     * 生成文件该链没有 {@code waitSeconds}，本开关不产生任何停顿；
     * 保留字段只为兼容 {@code ParkAfterHiveDownRoutes#setWaitAtSegmentEnd} 的既有调用。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private ParkAfterHiveDownPathJsonData() {
    }

    /** 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。 */
    private static Pose2d[] p() {
        return toFieldFrame(PathParkAfterHiveDown.POINTS);
    }

    /**
     * 按<b>当前</b>坐标系开关实时计算的红方起点：直接取 hiveDown 的终点位姿
     * （位置 {@code (-32.745869,-55.816756)}，航向下发帧 180°）。
     */
    public static Pose2d startPose() {
        return HiveDownPathJsonData.hiveDownEndRed();
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点 = hiveDown 蓝方终点（中心对称，航向 0°）。 */
    public static Pose2d startPoseBlue() {
        return HiveDownPathJsonData.hiveDownEndBlue();
    }

    /**
     * 停车段（红方）。
     *
     * <pre>
     *   [1] splineTo(p[1], tan 90°)
     *   [2] strafeToConstantHeading(p[2])
     *   [3] splineTo(p[3], tan 180°)
     * </pre>
     */
    private static List<Seg> segsParkAfterHiveDown() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, p[1], toFieldFrameAngle(Math.toRadians(90.0))),
                Seg.strafeTo(HeadingMode.CONSTANT, p[2], p[2].heading.toDouble()),
                Seg.splineTo(HeadingMode.TANGENT, p[3], toFieldFrameAngle(Math.toRadians(180.0))));
    }

    /** 红方 HIVE 下方发射后的停车路径（3 段）。 */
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
