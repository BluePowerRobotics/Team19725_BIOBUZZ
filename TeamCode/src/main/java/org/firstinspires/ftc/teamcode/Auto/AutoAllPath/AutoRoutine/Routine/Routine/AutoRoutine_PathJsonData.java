package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.Routine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * 由 {@code path1.pp.json} 与 {@code path3new.pp.json} 导出的路径数据。
 *
 * <p>坐标换算、蓝方中心对称、轨迹构建（含起点 1 in 吸附）与自适应停靠均继承自
 * {@link RoutinePathDataBase}；本类只负责声明各段的控制点与 heading 类型。
 *
 * <p><b>渲染方式</b>由 {@link PathEngine#USE_TYPED_SPLINE} 决定：
 * {@code false}（正式版默认）= 4 in 弧长采样折线；{@code true} = 区分 heading 类型的 splineTo。
 *
 * <p><b>固定起点吸附</b>：正式程序开局视觉复位后，若复位位姿与该段设计起点相距 &lt; 1 in，
 * 仍用设计起点构建该段（消除定位噪声）；否则用复位后的实际位姿。
 */
public final class AutoRoutine_PathJsonData extends RoutinePathDataBase {

    // =====================================================================
    // 关键位姿（Pedro → RR，由基类 pedro() 换算）
    // =====================================================================

    /** path1.pp.json startPoint：(59, 8.81968504, 90°) */
    public static final Pose2d START_POSE = pedro(59, 8.81968504, 90);

    /** 第二发射点 = path1.pp.json line[1] 终点：(36, 115, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE = pedro(36, 115, -70);

    /** path1.pp.json 终点 = line[4] 终点：(8.84, 96, 0°) */
    public static final Pose2d PATH_END_POSE = pedro(8.84, 96, 0);

    /** 第一发射点 = path3new.pp.json line[0] 终点：(45, 21, 75°) */
    public static final Pose2d FIRST_SHOOT_POSE = pedro(45, 21, 75);

    /** line[4]（固定停靠段）的设计起点 = line[3] 终点：RR(-41, -24, 15°) */
    public static final Pose2d PARKING_SEG_START =
            new Pose2d(new Vector2d(-41, -24), Math.toRadians(15));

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
     * 是否在每段路径终点停顿。
     * <p>PathOnly 类程序设为 {@code true}；实际程序设为 {@code false}，终点不停顿、直接接下一个 Action。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private AutoRoutine_PathJsonData() {
    }

    // =====================================================================
    // path1.pp.json 各段
    // =====================================================================

    /**
     * line[0] + line[1]：起点 → 第二发射点。
     *
     * <pre>
     *   line[0] linear 90°→180°：control(44,27)、control(34,37)、end(13.11,48) h=270°
     *   line[1] linear 180°→-70°：无控制点，end(36,115) = 第二发射点 h=20°
     * </pre>
     */
    private static List<PathEngine.Seg> segsToSecondShoot() {
        return Arrays.asList(
                PathEngine.Seg.linear(
                        new Pose2d(pedroPoint(13.11, 48), Math.toRadians(270)),
                        pedroPoint(44, 27), pedroPoint(34, 37)),
                PathEngine.Seg.linear(SECOND_SHOOT_POSE)
                        .waitAfter(WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0));
    }

    /**
     * line[2] + line[3]：第二发射点 → line[3] 终点。
     *
     * <p>line[2] JSON 为 constant 90°（RR 180°），而进场航向为 20°，故用等值 linear 表达
     * 「段内先转到 180° 再保持」。
     */
    private static List<PathEngine.Seg> segsContinue() {
        return Arrays.asList(
                PathEngine.Seg.linearFrom(180,
                        new Pose2d(pedroPoint(48, 128), Math.toRadians(180))),
                PathEngine.Seg.linear(PARKING_SEG_START)
                        .waitAfter(WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0));
    }

    /** line[4]：停靠段。tangential，控制点 (34,100)、(24,96)，终点 {@link #PATH_END_POSE}。 */
    private static List<PathEngine.Seg> segsParking() {
        return Collections.singletonList(
                PathEngine.Seg.tangential(PATH_END_POSE, pedroPoint(34, 100), pedroPoint(24, 96)).reverse());
    }

    /** path3new line[0]：第二发射点 → 第一发射点（constant 75° → RR 165°）。 */
    private static List<PathEngine.Seg> segs3ToFirstShoot() {
        return Collections.singletonList(
                PathEngine.Seg.linearFrom(165, FIRST_SHOOT_POSE,
                        pedroPoint(26, 93), pedroPoint(24, 66), pedroPoint(15, 42)));
    }

    /** path3new 原路返回：第一发射点 → 第二发射点（航向 165° → 20°）。 */
    private static List<PathEngine.Seg> segs3Back() {
        return Collections.singletonList(
                PathEngine.Seg.linear(SECOND_SHOOT_POSE,
                        pedroPoint(15, 42), pedroPoint(24, 66), pedroPoint(26, 93)));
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
