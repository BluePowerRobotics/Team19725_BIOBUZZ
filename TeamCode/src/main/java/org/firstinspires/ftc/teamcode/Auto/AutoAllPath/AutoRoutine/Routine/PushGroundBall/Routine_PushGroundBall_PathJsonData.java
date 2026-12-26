package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.PushGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.Routine.path3new_waypoints;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * {@code pathAutoRoutine_PushGroundBall.java}（+ {@code path3new.java} 派生返回段）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类逐段照抄 {@code pathAutoRoutine_PushGroundBall.java} 里
 * {@code route(MecanumDrive)} 的 builder 调用链（RR 方法、切线常量、{@code setReversed} 位置、
 * {@code waitSeconds} 位置），点位<b>一律</b>取自同目录的
 * {@link pathAutoRoutine_PushGroundBall_waypoints#POINTS}，本类不再出现任何坐标字面量。
 *
 * <p>{@code path*_waypoints.POINTS} 的索引约定：0 = 起点，i = 第 i 次 builder 调用的目标位姿。
 *
 * <p>速度分配沿用原实现：前往第二发射点（第 1~4 段）走长路径档 54 in/s；
 * 第 5~6 段（继续）与第 7 段（停靠）走短路径档 47 in/s。
 */
public final class Routine_PushGroundBall_PathJsonData extends RoutinePathDataBase {

    /** 是否按生成文件的 {@code waitSeconds(...)} 在段末停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private Routine_PushGroundBall_PathJsonData() {
    }

    // =====================================================================
    // 关键位姿（全部取自 waypoints）
    // =====================================================================

    /** 起点（waypoints[0]） */
    public static final Pose2d START_POSE = toFieldFrame(pathAutoRoutine_PushGroundBall_waypoints.POINTS[0]);

    /** 第二发射点 = 第 4 段终点（waypoints[4]） */
    public static final Pose2d SECOND_SHOOT_POSE =
            toFieldFrame(pathAutoRoutine_PushGroundBall_waypoints.POINTS[4]);

    /** 第一发射点 = path3new 第 2 段终点 */
    public static final Pose2d FIRST_SHOOT_POSE = toFieldFrame(path3new_waypoints.POINTS[2]);

    /** 停靠段终点 = 第 7 段终点（waypoints[7]） */
    public static final Pose2d PARK_END_POSE =
            toFieldFrame(pathAutoRoutine_PushGroundBall_waypoints.POINTS[7]);

    /** 固定停靠段（第 7 段）的设计起点 = 第 6 段终点（waypoints[6]） */
    public static final Pose2d PARKING_SEG_START =
            toFieldFrame(pathAutoRoutine_PushGroundBall_waypoints.POINTS[6]);

    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);
    /** 蓝方停靠终点 */
    public static final Pose2d PARK_END_POSE_BLUE = mirror(PARK_END_POSE);
    /** 蓝方固定停靠段设计起点 */
    public static final Pose2d PARKING_SEG_START_BLUE = mirror(PARKING_SEG_START);

    /** 段末停顿秒数；{@link #WAIT_AT_SEGMENT_END} 为 false 时一律 0。 */
    private static double waitSec(double sec) {
        return WAIT_AT_SEGMENT_END ? sec : 0.0;
    }

    // =====================================================================
    // 位姿表（每次构建时按当前坐标系开关重新换算，Dashboard 切换后立即生效）
    // =====================================================================

    /** pathAutoRoutine_PushGroundBall 位姿表：生成文件帧 → 下发帧 */
    private static Pose2d[] p() {
        return toFieldFrame(pathAutoRoutine_PushGroundBall_waypoints.POINTS);
    }

    /** path3new 位姿表：生成文件帧 → 下发帧 */
    private static Pose2d[] p3() {
        return toFieldFrame(path3new_waypoints.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（供需要热切换的调用方）。 */
    public static Pose2d startPose() {
        return toFieldFrame(pathAutoRoutine_PushGroundBall_waypoints.POINTS[0]);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    // =====================================================================
    // pathAutoRoutine_PushGroundBall.java 各段
    // =====================================================================

    /**
     * 第 1~4 段：起点 → 第二发射点。
     *
     * <pre>
     *   [1] splineToSplineHeading(p[1], tan 90°)
     *   [2] splineTo(p[2], tan -90°)
     *   setReversed(true); [3] splineToSplineHeading(p[3], tan 180°)   wait 2.5
     *   [4] strafeToLinearHeading(p[4], p[4].heading)                  wait 3.0
     * </pre>
     */
    private static List<Seg> segsToSecondShoot() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, p[1], toFieldFrameAngle(Math.toRadians(90.0))),
                Seg.splineTo(HeadingMode.TANGENT, p[2], toFieldFrameAngle(Math.toRadians(-90.0))),
                Seg.splineTo(HeadingMode.SPLINE, p[3], toFieldFrameAngle(Math.toRadians(180.0)))
                        .reversed().waitAfter(waitSec(2.5)),
                Seg.strafeTo(HeadingMode.LINEAR, p[4], p[4].heading.toDouble())
                        .waitAfter(waitSec(3.0)));
    }

    /**
     * {@link #segsToSecondShoot()} 的「<b>仅推球段沿切线向前</b>」变体（PathOnly 调试用）。
     *
     * <p>只有第 1 段改成 {@code tangent}（车头始终对准行进方向），其余三条与正式版完全一致。
     * 该段的航向与切线同为 90°，两种写法几何一致，保留本方法只为兼容 {@code *PathOnly} OpMode。
     */
    private static List<Seg> segsToSecondShootTangential() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, p[1], toFieldFrameAngle(Math.toRadians(90.0))),
                Seg.splineTo(HeadingMode.TANGENT, p[2], toFieldFrameAngle(Math.toRadians(-90.0))),
                Seg.splineTo(HeadingMode.SPLINE, p[3], toFieldFrameAngle(Math.toRadians(180.0)))
                        .reversed().waitAfter(waitSec(2.5)),
                Seg.strafeTo(HeadingMode.LINEAR, p[4], p[4].heading.toDouble())
                        .waitAfter(waitSec(3.0)));
    }

    /**
     * 第 5~6 段：第二发射点 → 固定停靠段起点。
     *
     * <pre>
     *   [5] strafeToConstantHeading(p[5])                              wait 2.5
     *   [6] strafeToLinearHeading(p[6], p[6].heading)                  wait 3.0
     * </pre>
     */
    private static List<Seg> segsContinue() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.strafeTo(HeadingMode.CONSTANT, p[5], p[5].heading.toDouble())
                        .waitAfter(waitSec(2.5)),
                Seg.strafeTo(HeadingMode.LINEAR, p[6], p[6].heading.toDouble())
                        .waitAfter(waitSec(3.0)));
    }

    /**
     * 第 7 段：停靠段。
     *
     * <pre>
     *   setReversed(true); [7] splineToSplineHeading(p[7], tan 180°)
     * </pre>
     */
    private static List<Seg> segsParking() {
        Pose2d[] p = p();
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, p[7], toFieldFrameAngle(Math.toRadians(180.0)))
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

    /** 起点 → 第二发射点（第 1~4 段）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShoot(), p()[0]);
    }

    /** 起点 → 第二发射点，<b>仅第 1 段推球段沿切线向前</b>（PathOnly 专用）。 */
    public static Action buildPathToSecondShootTangential() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShootTangential(), p()[0]);
    }

    /** 第二发射点 → 固定停靠段起点（第 5~6 段）。 */
    public static Action buildPathContinue() {
        return run(SHORT_PATH_MAX_VEL, segsContinue(), p()[4]);
    }

    /** 第 7 段固定停靠段。 */
    public static Action buildPathParking() {
        return run(SHORT_PATH_MAX_VEL, segsParking(), p()[6]);
    }

    /** path3：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShoot() {
        return run(LONG_PATH_MAX_VEL, segs3ToFirstShoot(), p()[4]);
    }

    /** path3 原路返回：第一发射点 → 第二发射点。 */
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

    /** 蓝方：起点 → 第二发射点，<b>仅第 1 段推球段沿切线向前</b>（PathOnly 专用）。 */
    public static Action buildPathToSecondShootTangentialBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsToSecondShootTangential()),
                startPoseBlue());
    }

    /** 蓝方：第二发射点 → 固定停靠段起点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsContinue()), mirror(p()[4]));
    }

    /** 蓝方：第 7 段固定停靠段。 */
    public static Action buildPathParkingBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsParking()), mirror(p()[6]));
    }

    /** 蓝方：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3ToFirstShoot()), mirror(p()[4]));
    }

    /** 蓝方：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3Back()), mirror(p3()[2]));
    }

    // ===== TeamColor 派发 =====

    public static Action buildPathToSecondShoot(TeamColor c) {
        return c == TeamColor.RED ? buildPathToSecondShoot() : buildPathToSecondShootBlue();
    }

    public static Action buildPathContinue(TeamColor c) {
        return c == TeamColor.RED ? buildPathContinue() : buildPathContinueBlue();
    }

    public static Action buildPathParking(TeamColor c) {
        return c == TeamColor.RED ? buildPathParking() : buildPathParkingBlue();
    }

    public static Action buildPath3ToFirstShoot(TeamColor c) {
        return c == TeamColor.RED ? buildPath3ToFirstShoot() : buildPath3ToFirstShootBlue();
    }

    public static Action buildPath3BackToSecondShoot(TeamColor c) {
        return c == TeamColor.RED ? buildPath3BackToSecondShoot() : buildPath3BackToSecondShootBlue();
    }

    /**
     * <b>自适应停靠</b>：已在第 6 段终点附近 → 走第 7 段固定停靠；
     * 中途被计时器触发 → 外车道自适应停靠（绕开 Hive）。
     */
    public static Action buildPathParkingSmart(TeamColor c) {
        return c == TeamColor.RED
                ? smartPark(TeamColor.RED, p()[7], segsParking(),
                        SHORT_PATH_MAX_VEL, p()[6])
                : smartPark(TeamColor.BLUE, mirror(p()[7]), PathEngine.mirror(segsParking()),
                        SHORT_PATH_MAX_VEL, mirror(p()[6]));
    }

    /** 仅<b>推球段</b>（第 1 段）：前往取球点的途中先放下铲子，只跑这一段。 */
    public static Action buildPushSegOnly(TeamColor c) {
        List<Seg> push = Collections.singletonList(segsToSecondShoot().get(0));
        return c == TeamColor.RED
                ? run(LONG_PATH_MAX_VEL, push, p()[0])
                : run(LONG_PATH_MAX_VEL, PathEngine.mirror(push), startPoseBlue());
    }

    /** 推球段之后（第 2~4 段）：前往第二发射点；调用前先抬起铲子。 */
    public static Action buildAfterPushToSecondShoot(TeamColor c) {
        List<Seg> segs = segsToSecondShoot().subList(1, 4);
        return c == TeamColor.RED
                ? run(LONG_PATH_MAX_VEL, segs)
                : run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs));
    }
}
