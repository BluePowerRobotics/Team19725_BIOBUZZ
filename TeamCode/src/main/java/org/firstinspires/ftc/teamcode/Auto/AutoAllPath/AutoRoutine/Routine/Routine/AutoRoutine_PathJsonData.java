package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.Routine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * {@code path1.java} + {@code path3new.java} 两条 Road Runner 生成路线的数据类。
 *
 * <p><b>唯一权威</b>：本类逐段照抄 {@code path1.java} / {@code path3new.java} 里
 * {@code route(MecanumDrive)} 的 builder 调用链（RR 方法、切线常量、{@code setReversed} 位置、
 * {@code waitSeconds} 位置），点位<b>一律</b>取自同目录同名的
 * {@link path1_waypoints#POINTS} / {@link path3new_waypoints#POINTS}，
 * 本类不再出现任何坐标字面量。
 *
 * <p>{@code path*_waypoints.POINTS} 的索引约定：0 = 起点，i = 第 i 次 builder 调用的目标位姿。
 *
 * <p>坐标换算、蓝方中心对称、轨迹构建（含起点 1 in 吸附）与自适应停靠均继承自
 * {@link RoutinePathDataBase}；段列表由 {@link PathEngine} 还原成等价的 Road Runner 调用序列。
 */
public final class AutoRoutine_PathJsonData extends RoutinePathDataBase {

    // =====================================================================
    // 关键位姿（全部取自 path1_waypoints / path3new_waypoints）
    // =====================================================================

    /** path1 起点（waypoints[0]） */
    public static final Pose2d START_POSE = toFieldFrame(path1_waypoints.POINTS[0]);

    /** 第二发射点 = path1 第 2 段终点（waypoints[2]） */
    public static final Pose2d SECOND_SHOOT_POSE = toFieldFrame(path1_waypoints.POINTS[2]);

    /** path1 终点（waypoints[5]） */
    public static final Pose2d PATH_END_POSE = toFieldFrame(path1_waypoints.POINTS[5]);

    /** 固定停靠段（path1 第 5 段）的设计起点 = 第 4 段终点（waypoints[4]） */
    public static final Pose2d PARKING_SEG_START = toFieldFrame(path1_waypoints.POINTS[4]);

    /** 第一发射点 = path3new 第 2 段终点（waypoints[2]） */
    public static final Pose2d FIRST_SHOOT_POSE = toFieldFrame(path3new_waypoints.POINTS[2]);

    // ===== 蓝方：红方中心对称 =====

    /** 蓝方起点 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);
    /** 蓝方第二发射点 */
    public static final Pose2d SECOND_SHOOT_POSE_BLUE = mirror(SECOND_SHOOT_POSE);
    /** 蓝方停靠终点 */
    public static final Pose2d PATH_END_POSE_BLUE = mirror(PATH_END_POSE);
    /** 蓝方第一发射点 */
    public static final Pose2d FIRST_SHOOT_POSE_BLUE = mirror(FIRST_SHOOT_POSE);
    /** 蓝方固定停靠段设计起点 */
    public static final Pose2d PARKING_SEG_START_BLUE = mirror(PARKING_SEG_START);

    /**
     * 是否按生成文件的 {@code waitSeconds(...)} 在段末停顿。
     * <p>PathOnly 类程序设为 {@code true}；实际程序设为 {@code false}，段间不停顿、直接接下一段。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private AutoRoutine_PathJsonData() {
    }

    /** 段末停顿秒数；{@link #WAIT_AT_SEGMENT_END} 为 false 时一律 0。 */
    private static double waitSec(double sec) {
        return WAIT_AT_SEGMENT_END ? sec : 0.0;
    }

    // =====================================================================
    // 位姿表（每次构建时按当前坐标系开关重新换算，Dashboard 切换后立即生效）
    // =====================================================================

    /** path1 位姿表：生成文件帧 → 下发帧 */
    private static Pose2d[] p1() {
        return toFieldFrame(path1_waypoints.POINTS);
    }

    /** path3new 位姿表：生成文件帧 → 下发帧 */
    private static Pose2d[] p3() {
        return toFieldFrame(path3new_waypoints.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（供需要热切换的调用方）。 */
    public static Pose2d startPose() {
        return toFieldFrame(path1_waypoints.POINTS[0]);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    // =====================================================================
    // path1.java 各段
    // =====================================================================

    /**
     * path1 第 1~2 段：起点 → 第二发射点。
     *
     * <pre>
     *   [1] splineToLinearHeading(p[1], tan 180°)          wait 2.5
     *   [2] strafeToSplineHeading(p[2], p[2].heading)       wait 3.0
     * </pre>
     */
    private static List<Seg> segsToSecondShoot() {
        Pose2d[] p = p1();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.LINEAR, p[1], toFieldFrameAngle(Math.toRadians(180.0)))
                        .waitAfter(waitSec(2.5)),
                Seg.strafeTo(HeadingMode.SPLINE, p[2], p[2].heading.toDouble())
                        .waitAfter(waitSec(3.0)));
    }

    /**
     * path1 第 3~4 段：第二发射点 → 第 4 段终点（= 固定停靠段起点）。
     *
     * <pre>
     *   [3] strafeToSplineHeading(p[3], p[3].heading)       wait 2.5
     *   [4] strafeToSplineHeading(p[4], p[4].heading)       wait 3.0
     * </pre>
     */
    private static List<Seg> segsContinue() {
        Pose2d[] p = p1();
        return Arrays.asList(
                Seg.strafeTo(HeadingMode.SPLINE, p[3], p[3].heading.toDouble())
                        .waitAfter(waitSec(2.5)),
                Seg.strafeTo(HeadingMode.SPLINE, p[4], p[4].heading.toDouble())
                        .waitAfter(waitSec(3.0)));
    }

    /**
     * path1 第 5 段：停靠段。
     *
     * <pre>
     *   setReversed(true); [5] splineToSplineHeading(p[5], tan 180°)
     * </pre>
     */
    private static List<Seg> segsParking() {
        Pose2d[] p = p1();
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, p[5], toFieldFrameAngle(Math.toRadians(180.0)))
                        .reversed());
    }

    /**
     * path3new 全程（2 段）：第二发射点 → 第一发射点。
     *
     * <pre>
     *   setReversed(true); [1] splineToSplineHeading(p[1], tan -90°)
     *   setReversed(true); [2] splineToSplineHeading(p[2], tan -90°)
     * </pre>
     */
    private static List<Seg> segs3ToFirstShoot() {
        Pose2d[] p = p3();
        double tan = toFieldFrameAngle(Math.toRadians(-90.0));
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, p[1], tan).reversed(),
                Seg.splineTo(HeadingMode.SPLINE, p[2], tan).reversed());
    }

    /**
     * path3new 原路返回：第一发射点 → 第二发射点。
     *
     * <p>path3new 只有「去程」，返回按<b>原路逆行</b>生成（不新增坐标）：
     * 终点依次取去程各段起点（p[1] → p[0]），切线沿用去程切线。
     */
    private static List<Seg> segs3Back() {
        Pose2d[] p = p3();
        double tan = toFieldFrameAngle(Math.toRadians(-90.0));
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, p[1], tan).reversed(),
                Seg.splineTo(HeadingMode.SPLINE, p[0], tan).reversed());
    }

    // =====================================================================
    // 红方对外 API
    // =====================================================================

    /** 起点 → 第二发射点（path1 第 1~2 段）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShoot(), p1()[0]);
    }

    /** 第二发射点 → 第 4 段终点（path1 第 3~4 段）。 */
    public static Action buildPathContinue() {
        return run(SHORT_PATH_MAX_VEL, segsContinue(), p1()[2]);
    }

    /** path1 第 5 段（停靠）。 */
    public static Action buildPathParking() {
        return run(LONG_PATH_MAX_VEL, segsParking(), p1()[4]);
    }

    /** path3new：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShoot() {
        return run(LONG_PATH_MAX_VEL, segs3ToFirstShoot(), p3()[0]);
    }

    /** path3new 原路返回：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segs3Back(), p3()[2]);
    }

    // =====================================================================
    // 蓝方对外 API（红方段列表中心对称；镜像在帧转换之后执行）
    // =====================================================================

    /** 蓝方：起点 → 第二发射点。 */
    public static Action buildPathToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsToSecondShoot()), startPoseBlue());
    }

    /** 蓝方：第二发射点 → 第 4 段终点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsContinue()), mirror(p1()[2]));
    }

    /** 蓝方：停靠段。 */
    public static Action buildPathParkingBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsParking()), mirror(p1()[4]));
    }

    /** 蓝方：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3ToFirstShoot()), mirror(p3()[0]));
    }

    /** 蓝方：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3Back()), mirror(p3()[2]));
    }

    // ===== TeamColor 派发 =====

    /** 按队伍颜色返回起点位姿（红 startPose() / 蓝 startPoseBlue()）。 */
    public static Pose2d startPose(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? startPose() : startPoseBlue();
    }

    public static Action buildPathToSecondShoot(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathToSecondShoot() : buildPathToSecondShootBlue();
    }

    public static Action buildPathContinue(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathContinue() : buildPathContinueBlue();
    }

    public static Action buildPathParking(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathParking() : buildPathParkingBlue();
    }

    public static Action buildPath3ToFirstShoot(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPath3ToFirstShoot() : buildPath3ToFirstShootBlue();
    }

    public static Action buildPath3BackToSecondShoot(TeamColor teamColor) {
        return teamColor == TeamColor.RED
                ? buildPath3BackToSecondShoot() : buildPath3BackToSecondShootBlue();
    }

    /**
     * <b>自适应停靠</b>：已在第 4 段终点附近 → 走 path1 第 5 段；
     * 中途被计时器触发 → 外车道自适应停靠（绕开 Hive）。
     */
    public static Action buildPathParkingSmart(TeamColor teamColor) {
        return teamColor == TeamColor.RED
                ? smartPark(TeamColor.RED, p1()[5], segsParking(),
                        LONG_PATH_MAX_VEL, p1()[4])
                : smartPark(TeamColor.BLUE, mirror(p1()[5]), PathEngine.mirror(segsParking()),
                        LONG_PATH_MAX_VEL, mirror(p1()[4]));
    }
}
