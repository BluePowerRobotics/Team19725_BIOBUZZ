package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.PushGroundBall;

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
 * 由 {@code Routine/PushGroundBall/pathAutoRoutine-PushGroundBall.pp.json} 导出的路径数据。
 *
 * <p>坐标换算、蓝方中心对称、轨迹构建（含起点 1 in 吸附）与自适应停靠均继承自
 * {@link RoutinePathDataBase}；本类只按 JSON <b>line 顺序逐条</b>声明 {@link Seg}，
 * 由 {@link PathEngine} 直译成 Road Runner 的 {@code splineTo* / strafeTo*} 调用，
 * 不做贝塞尔复刻、不做采样插点。
 *
 * <p>速度分配：line[0-3]、第一发射点往返共 4 段的去程走长路径档 54 in/s；
 * line[4] / line[5] / line[6]（停靠）走短路径档 47 in/s。
 */
public final class Routine_PushGroundBall_PathJsonData extends RoutinePathDataBase {

    /** 是否按 JSON 的 {@code waitAfterMs} 在段末停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private Routine_PushGroundBall_PathJsonData() {
    }

    // =====================================================================
    // 关键位姿
    // =====================================================================

    /** pathAutoRoutine-PushGroundBall 起点：Pedro(59, 8.81968504, 90°) */
    public static final Pose2d START_POSE = pedro(59, 8.81968504, 90);

    /** 第二发射点 = line[3] 终点：Pedro(36.7, 122.1, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE = pedro(36.7, 122.1, -70);

    /** 第一发射点 = path3new.pp.json line[1] 终点：Pedro(37.5, 15.5, 75°) */
    public static final Pose2d FIRST_SHOOT_POSE = pedro(37.5, 15.5, 75);

    /** 停靠段终点 = line[6] 终点：Pedro(8.84, 96, 0°) */
    public static final Pose2d PARK_END_POSE = pedro(8.84, 96, 0);

    /** 固定停靠段（line[6]）的设计起点 = line[5] 终点：Pedro(59.82, 117, -75°) */
    public static final Pose2d PARKING_SEG_START = pedro(59.82, 117, -75);

    /** line[0] 终点：Pedro(61.7, 23.5, 90°) */
    private static final Pose2d PUSH_ENTRY_POSE = pedro(61.7, 23.5, 90);
    /** line[1] 终点：Pedro(13.11, 13.9, -90°) */
    private static final Pose2d PUSH_END_POSE = pedro(13.11, 13.9, -90);
    /** line[2] 终点：Pedro(13.11, 48, 180°) */
    private static final Pose2d PEN_STROKE_END = pedro(13.11, 48, 180);
    /** line[4] 终点：Pedro(46, 127.6, 90°) */
    private static final Pose2d ABOVE_SHOOT_2_POSE = pedro(46, 127.6, 90);
    /** path3new.pp.json line[0] 终点：Pedro(24, 68.29744225288374, 75°) */
    private static final Pose2d PATH3_MID_POSE = pedro(24, 68.29744225288374, 75);

    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);
    /** 蓝方停靠终点 */
    public static final Pose2d PARK_END_POSE_BLUE = mirror(PARK_END_POSE);
    /** 蓝方固定停靠段设计起点 */
    public static final Pose2d PARKING_SEG_START_BLUE = mirror(PARKING_SEG_START);

    /** JSON 的 {@code waitAfterMs} → 秒；{@link #WAIT_AT_SEGMENT_END} 为 false 时一律 0。 */
    private static double waitMs(double ms) {
        return WAIT_AT_SEGMENT_END ? ms / 1000.0 : 0.0;
    }

    // =====================================================================
    // pathAutoRoutine-PushGroundBall.pp.json 各段
    // =====================================================================

    /**
     * line[0] + line[1] + line[2] + line[3]：起点 → 第二发射点。
     *
     * <pre>
     *   line[0] splineTo / spline  ：end(61.7, 23.5) h=90°，切线 90°，waitAfter 0
     *   line[1] splineTo / tangent ：end(13.11, 13.9) h=-90°，切线 -90°，waitAfter 0
     *   line[2] splineTo / spline  ：end(13.11, 48) h=180°，切线 180°，reversed，waitAfter 2500
     *   line[3] strafeTo / linear  ：end(36.7, 122.1) h=-70°，waitAfter 3000
     * </pre>
     */
    private static List<Seg> segsToSecondShoot() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, PUSH_ENTRY_POSE, pedroAngle(90)),
                Seg.splineTo(HeadingMode.TANGENT, PUSH_END_POSE, pedroAngle(-90)),
                Seg.splineTo(HeadingMode.SPLINE, PEN_STROKE_END, pedroAngle(180))
                        .reversed().waitAfter(waitMs(2500)),
                Seg.strafeTo(HeadingMode.LINEAR, SECOND_SHOOT_POSE, pedroAngle(-70))
                        .waitAfter(waitMs(3000)));
    }

    /**
     * {@link #segsToSecondShoot()} 的「<b>仅推球段沿切线向前</b>」变体（PathOnly 调试用）。
     *
     * <p>只有 line[0] 改成 {@code tangent}（车头始终对准行进方向），其余三条与正式版完全一致。
     * 注意 line[0] 的 JSON 里 {@code headingDeg} 与 {@code endTangentDeg} 都是 90°，两种写法几何一致，
     * 保留本方法只为兼容 {@code *PathOnly} OpMode。
     */
    private static List<Seg> segsToSecondShootTangential() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, PUSH_ENTRY_POSE, pedroAngle(90)),
                Seg.splineTo(HeadingMode.TANGENT, PUSH_END_POSE, pedroAngle(-90)),
                Seg.splineTo(HeadingMode.SPLINE, PEN_STROKE_END, pedroAngle(180))
                        .reversed().waitAfter(waitMs(2500)),
                Seg.strafeTo(HeadingMode.LINEAR, SECOND_SHOOT_POSE, pedroAngle(-70))
                        .waitAfter(waitMs(3000)));
    }

    /**
     * line[4] + line[5]：第二发射点 → 固定停靠段起点。
     *
     * <pre>
     *   line[4] strafeTo / constant ：end(46, 127.6) h=90°，waitAfter 2500
     *   line[5] strafeTo / linear   ：end(59.82, 117) h=-75°，waitAfter 3000
     * </pre>
     */
    private static List<Seg> segsContinue() {
        return Arrays.asList(
                Seg.strafeTo(HeadingMode.CONSTANT, ABOVE_SHOOT_2_POSE, pedroAngle(90))
                        .waitAfter(waitMs(2500)),
                Seg.strafeTo(HeadingMode.LINEAR, PARKING_SEG_START, pedroAngle(-75))
                        .waitAfter(waitMs(3000)));
    }

    /**
     * line[6]：停靠段。
     *
     * <pre>
     *   line[6] splineTo / spline ：end(8.84, 96) h=0°，切线 180°，reversed，waitAfter 0
     * </pre>
     */
    private static List<Seg> segsParking() {
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, PARK_END_POSE, pedroAngle(180)).reversed());
    }

    /**
     * path3new.pp.json 全程（line[0] + line[1]）：第二发射点 → 第一发射点。
     *
     * <pre>
     *   line[0] splineTo / spline ：end(24, 68.29744225288374) h=75°，切线 -90°，reversed
     *   line[1] splineTo / spline ：end(37.5, 15.5) h=75°，切线 -90°，reversed
     * </pre>
     */
    private static List<Seg> segs3ToFirstShoot() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, PATH3_MID_POSE, pedroAngle(-90)).reversed(),
                Seg.splineTo(HeadingMode.SPLINE, FIRST_SHOOT_POSE, pedroAngle(-90)).reversed());
    }

    /**
     * path3new 原路返回：第一发射点 → 第二发射点。
     *
     * <p>path3new.pp.json 只有「去程」，返回按<b>原路逆行</b>生成（不新增坐标）：
     * 终点依次取去程各 line 的起点，切线沿用去程切线（{@code reversed} 会按「切线 + 180°」下发），
     * 末段终点即 path3new 的 startPoint = 第二发射点，航向取发射朝向 -70°。
     */
    private static List<Seg> segs3Back() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, PATH3_MID_POSE, pedroAngle(-90)).reversed(),
                Seg.splineTo(HeadingMode.SPLINE, SECOND_SHOOT_POSE, pedroAngle(-90)).reversed());
    }

    // =====================================================================
    // 红方对外 API
    // =====================================================================

    /** 起点 → 第二发射点（line[0] ~ line[3]）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShoot(), START_POSE);
    }

    /** 起点 → 第二发射点，<b>仅 line[0] 推球段沿切线向前</b>（PathOnly 专用）。 */
    public static Action buildPathToSecondShootTangential() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShootTangential(), START_POSE);
    }

    /** 第二发射点 → 固定停靠段起点（line[4] + line[5]）。 */
    public static Action buildPathContinue() {
        return run(SHORT_PATH_MAX_VEL, segsContinue(), SECOND_SHOOT_POSE);
    }

    /** line[6] 固定停靠段。 */
    public static Action buildPathParking() {
        return run(SHORT_PATH_MAX_VEL, segsParking(), PARKING_SEG_START);
    }

    /** path3：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShoot() {
        return run(LONG_PATH_MAX_VEL, segs3ToFirstShoot(), SECOND_SHOOT_POSE);
    }

    /** path3 原路返回：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segs3Back(), FIRST_SHOOT_POSE);
    }

    // =====================================================================
    // 蓝方对外 API（红方段列表中心对称）
    // =====================================================================

    /** 蓝方：起点 → 第二发射点。 */
    public static Action buildPathToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsToSecondShoot()), START_POSE_BLUE);
    }

    /** 蓝方：起点 → 第二发射点，<b>仅 line[0] 推球段沿切线向前</b>（PathOnly 专用）。 */
    public static Action buildPathToSecondShootTangentialBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsToSecondShootTangential()), START_POSE_BLUE);
    }

    /** 蓝方：第二发射点 → 固定停靠段起点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsContinue()), mirror(SECOND_SHOOT_POSE));
    }

    /** 蓝方：line[6] 固定停靠段。 */
    public static Action buildPathParkingBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsParking()), PARKING_SEG_START_BLUE);
    }

    /** 蓝方：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3ToFirstShoot()), mirror(FIRST_SHOOT_POSE));
    }

    /** 蓝方：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3Back()), mirror(SECOND_SHOOT_POSE));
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
     * <b>自适应停靠</b>：已在 line[5] 终点附近 → 走固定 line[6]；
     * 中途被计时器触发 → 外车道自适应停靠（绕开 Hive）。
     */
    public static Action buildPathParkingSmart(TeamColor c) {
        return c == TeamColor.RED
                ? smartPark(TeamColor.RED, PARK_END_POSE, segsParking(),
                        SHORT_PATH_MAX_VEL, PARKING_SEG_START)
                : smartPark(TeamColor.BLUE, PARK_END_POSE_BLUE, PathEngine.mirror(segsParking()),
                        SHORT_PATH_MAX_VEL, PARKING_SEG_START_BLUE);
    }

    /** 仅<b>推球段</b>（line[0]）：前往取球点的途中先放下铲子，只跑这一段。 */
    public static Action buildPushSegOnly(TeamColor c) {
        List<Seg> push = Collections.singletonList(segsToSecondShoot().get(0));
        return c == TeamColor.RED
                ? run(LONG_PATH_MAX_VEL, push, START_POSE)
                : run(LONG_PATH_MAX_VEL, PathEngine.mirror(push), START_POSE_BLUE);
    }

    /** 推球段之后（line[1] + line[2] + line[3]）：前往第二发射点；调用前先抬起铲子。 */
    public static Action buildAfterPushToSecondShoot(TeamColor c) {
        List<Seg> segs = segsToSecondShoot().subList(1, 4);
        return c == TeamColor.RED
                ? run(LONG_PATH_MAX_VEL, segs)
                : run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs));
    }
}
