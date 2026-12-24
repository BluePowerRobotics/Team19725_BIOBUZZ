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
 * 由 {@code path1.pp.json} 与 {@code path3new.pp.json} 导出的路径数据。
 *
 * <p>坐标换算、蓝方中心对称、轨迹构建（含起点 1 in 吸附）与自适应停靠均继承自
 * {@link RoutinePathDataBase}；本类只负责按 JSON <b>line 顺序逐条</b>声明 {@link Seg}
 * （{@code route} + {@code headingMode} + {@code endPoint} + {@code endTangentDeg}
 * + {@code reversed} + {@code waitAfterMs}），由 {@link PathEngine} 直译成 Road Runner 的
 * {@code splineTo* / strafeTo*} 调用，不做贝塞尔复刻、不做采样插点。
 *
 * <p><b>固定起点吸附</b>：正式程序开局视觉复位后，若复位位姿与该段设计起点相距 &lt; 1 in，
 * 仍用设计起点构建该段（消除定位噪声）；否则用复位后的实际位姿。
 */
public final class AutoRoutine_PathJsonData extends RoutinePathDataBase {

    // =====================================================================
    // 关键位姿（Pedro → RR，由基类 pedro() 换算）
    // =====================================================================

    /** path1.pp.json startPoint：(52, 8.81968504, 90°) */
    public static final Pose2d START_POSE = pedro(52, 8.81968504, 90);

    /** 第二发射点 = path1.pp.json line[1] 终点：(36.7, 122.1, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE = pedro(36.7, 122.1, -70);

    /** path1.pp.json 终点 = line[4] 终点：(8.84, 96, 0°) */
    public static final Pose2d PATH_END_POSE = pedro(8.84, 96, 0);

    /** 第一发射点 = path3new.pp.json line[1] 终点：(37.5, 15.5, 75°) */
    public static final Pose2d FIRST_SHOOT_POSE = pedro(37.5, 15.5, 75);

    /** line[4]（固定停靠段）的设计起点 = line[3] 终点：(59.7, 117, -75°) */
    public static final Pose2d PARKING_SEG_START = pedro(59.7, 117, -75);

    /** path1.pp.json line[0] 终点（Pen Stroke 前一笔）：(16.21533864, 44, 180°) */
    private static final Pose2d PEN_STROKE_END = pedro(16.21533864, 44, 180);

    /** path1.pp.json line[2] 终点（第二发射点上方）：(46, 127.6, 90°) */
    private static final Pose2d ABOVE_SHOOT_2_POSE = pedro(46, 127.6, 90);

    /** path3new.pp.json line[0] 终点：(24, 68.29744225288374, 75°) */
    private static final Pose2d PATH3_MID_POSE = pedro(24, 68.29744225288374, 75);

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
     * 是否按 JSON 的 {@code waitAfterMs} 在段末停顿。
     * <p>PathOnly 类程序设为 {@code true}；实际程序设为 {@code false}，段间不停顿、直接接下一段。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private AutoRoutine_PathJsonData() {
    }

    /** JSON 的 {@code waitAfterMs} → 秒；{@link #WAIT_AT_SEGMENT_END} 为 false 时一律 0。 */
    private static double waitMs(double ms) {
        return WAIT_AT_SEGMENT_END ? ms / 1000.0 : 0.0;
    }

    // =====================================================================
    // path1.pp.json 各段
    // =====================================================================

    /**
     * line[0] + line[1]：起点 → 第二发射点。
     *
     * <pre>
     *   line[0] splineTo / linear ：end(16.21533864, 44) h=180°，切线 180°，waitAfter 2500 ms
     *   line[1] strafeTo / spline ：end(36.7, 122.1) h=-70°，切线 -70°，waitAfter 3000 ms
     * </pre>
     */
    private static List<Seg> segsToSecondShoot() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.LINEAR, PEN_STROKE_END, pedroAngle(180))
                        .waitAfter(waitMs(2500)),
                Seg.strafeTo(HeadingMode.SPLINE, SECOND_SHOOT_POSE, pedroAngle(-70))
                        .waitAfter(waitMs(3000)));
    }

    /**
     * line[2] + line[3]：第二发射点 → line[3] 终点（= 固定停靠段起点）。
     *
     * <pre>
     *   line[2] strafeTo / spline ：end(46, 127.6) h=90°，waitAfter 2500 ms
     *   line[3] strafeTo / spline ：end(59.7, 117) h=-75°，切线 -75°，waitAfter 3000 ms
     * </pre>
     */
    private static List<Seg> segsContinue() {
        return Arrays.asList(
                Seg.strafeTo(HeadingMode.SPLINE, ABOVE_SHOOT_2_POSE, pedroAngle(90))
                        .waitAfter(waitMs(2500)),
                Seg.strafeTo(HeadingMode.SPLINE, PARKING_SEG_START, pedroAngle(-75))
                        .waitAfter(waitMs(3000)));
    }

    /**
     * line[4]：停靠段。
     *
     * <pre>
     *   line[4] splineTo / spline ：end(8.84, 96) h=0°，切线 180°，reversed，waitAfter 0
     * </pre>
     */
    private static List<Seg> segsParking() {
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, PATH_END_POSE, pedroAngle(180)).reversed());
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

    /** 起点 → 第二发射点（line[0] + line[1]）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShoot(), START_POSE);
    }

    /** 第二发射点 → line[3] 终点（line[2] + line[3]）。 */
    public static Action buildPathContinue() {
        return run(SHORT_PATH_MAX_VEL, segsContinue(), SECOND_SHOOT_POSE);
    }

    /** 固定停靠段（line[4]）。 */
    public static Action buildPathParking() {
        return run(LONG_PATH_MAX_VEL, segsParking(), PARKING_SEG_START);
    }

    /** path3new：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShoot() {
        return run(LONG_PATH_MAX_VEL, segs3ToFirstShoot(), SECOND_SHOOT_POSE);
    }

    /** path3new 原路返回：第一发射点 → 第二发射点。 */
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

    /** 蓝方：第二发射点 → line[3] 终点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsContinue()), SECOND_SHOOT_POSE_BLUE);
    }

    /** 蓝方：固定停靠段。 */
    public static Action buildPathParkingBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsParking()), PARKING_SEG_START_BLUE);
    }

    /** 蓝方：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3ToFirstShoot()), SECOND_SHOOT_POSE_BLUE);
    }

    /** 蓝方：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3Back()), FIRST_SHOOT_POSE_BLUE);
    }

    // ===== TeamColor 派发 =====

    /** 按队伍颜色返回起点位姿（红 START_POSE / 蓝 START_POSE_BLUE）。 */
    public static Pose2d startPose(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? START_POSE : START_POSE_BLUE;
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
     * <b>自适应停靠</b>：已在 line[3] 终点附近 → 走固定 line[4]；
     * 中途被计时器触发 → 外车道自适应停靠（绕开 Hive）。
     */
    public static Action buildPathParkingSmart(TeamColor teamColor) {
        return teamColor == TeamColor.RED
                ? smartPark(TeamColor.RED, PATH_END_POSE, segsParking(),
                        LONG_PATH_MAX_VEL, PARKING_SEG_START)
                : smartPark(TeamColor.BLUE, PATH_END_POSE_BLUE, PathEngine.mirror(segsParking()),
                        LONG_PATH_MAX_VEL, PARKING_SEG_START_BLUE);
    }
}
