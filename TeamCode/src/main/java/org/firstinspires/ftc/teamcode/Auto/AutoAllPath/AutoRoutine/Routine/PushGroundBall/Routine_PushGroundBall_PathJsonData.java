package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.PushGroundBall;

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
 * 由 {@code Routine/PushGroundBall/pathAutoRoutine-PushGroundBall.pp.json} 与
 * {@code Routine/Routine/path3.pp.json} 导出的路径数据。
 *
 * <p>坐标换算、蓝方中心对称、轨迹构建（含起点 1 in 吸附）与自适应停靠均继承自
 * {@link RoutinePathDataBase}；本类只声明各段控制点与 heading 类型。
 *
 * <p><b>渲染方式</b>由 {@link PathEngine#USE_TYPED_SPLINE} 决定：
 * {@code false}（正式版默认）= 4 in 弧长采样折线；{@code true} = 区分 heading 类型的 splineTo。
 *
 * <p>速度分配：line[0-2]、path3 两段走长路径档 54 in/s；line[3] / line[4] / line[5] 走短路径档 47 in/s。
 */
public final class Routine_PushGroundBall_PathJsonData extends RoutinePathDataBase {

    /** 是否在各段终点按 JSON waitAfterMs 停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private Routine_PushGroundBall_PathJsonData() {
    }

    // =====================================================================
    // 关键位姿
    // =====================================================================

    /** pathAutoRoutine-PushGroundBall 起点：Pedro(59, 8.82, 90°) */
    public static final Pose2d START_POSE = pedro(59, 8.81968504, 90);

    /** 第二发射点：Pedro(36, 115, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE = pedro(36, 115, -70);

    /** 第一发射点：Pedro(48, 24, 75°) — path3.pp.json 终点 */
    public static final Pose2d FIRST_SHOOT_POSE = pedro(48, 24, 75);

    /** 停靠段终点：Pedro(8.84, 96, 0°) */
    public static final Pose2d PARK_END_POSE = pedro(8.84, 96, 0);

    /** line[5]（固定停靠段）的设计起点 = line[4] 终点：RR(-41, -24, 15°) */
    public static final Pose2d PARKING_SEG_START =
            new Pose2d(new Vector2d(-41, -24), Math.toRadians(15));

    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);
    /** 蓝方停靠终点 */
    public static final Pose2d PARK_END_POSE_BLUE = mirror(PARK_END_POSE);
    /** 蓝方固定停靠段设计起点 */
    public static final Pose2d PARKING_SEG_START_BLUE = mirror(PARKING_SEG_START);

    // =====================================================================
    // pathAutoRoutine-PushGroundBall.pp.json 各段
    // =====================================================================

    /**
     * line[0] 推球 + line[1] 去线 + line[2] Pen Stroke：起点 → 第二发射点。
     *
     * <pre>
     * line[0] linear 90°→-90°（4 控制点）：C(59,21)、C(55,29)、C(34,34)、C(19,40)，E(13.11,15) h=0°
     * line[1] linear -90°→180°（2 控制点）：C(12,20)、C(50,48)，E(13.11,48) h=270°
     * line[2] linear 180°→-70°（无控制点）：E(36,115) = 第二发射点 h=20°
     * </pre>
     */
    private static List<PathEngine.Seg> segsToSecondShoot() {
        return Arrays.asList(
                PathEngine.Seg.linear(pedro(13.11, 15, -90),
                        pedroPoint(59, 21), pedroPoint(55, 29), pedroPoint(34, 34), pedroPoint(19, 40)),
                PathEngine.Seg.linear(pedro(13.11, 48, 180),
                        pedroPoint(12, 20), pedroPoint(50, 48)),
                PathEngine.Seg.linear(SECOND_SHOOT_POSE)
                        .waitAfter(WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0));
    }

    /**
     * 首段的「<b>仅推球段沿切线向前</b>」变体（PathOnly 调试用）。
     *
     * <p><b>只有 line[0]（推球）</b>改为 {@code tangential} 且不 reverse：车头始终对准行进方向，
     * 不再按 JSON 的 linear 在推球途中转头。line[1]、line[2] 与
     * {@link #segsToSecondShoot()} 完全一致（JSON linear 原义），到达第二发射点仍是 20° 瞄准朝向。
     *
     * <p>line[0] 的终点航向写成该段<b>末端切线</b>（Pedro −103.3°），使 line[1] 的
     * 「进场航向」与推球结束时的真实车头一致，段间不出现跳变。
     */
    private static List<PathEngine.Seg> segsToSecondShootTangential() {
        return Arrays.asList(
                // line[0] 推球：航向 = 切线（正向）
                PathEngine.Seg.tangential(pedro(13.11, 15, -103.3),
                        pedroPoint(59, 21), pedroPoint(55, 29), pedroPoint(34, 34), pedroPoint(19, 40)),
                // line[1] / line[2]：与正式版一致
                PathEngine.Seg.linear(pedro(13.11, 48, 180),
                        pedroPoint(12, 20), pedroPoint(50, 48)),
                PathEngine.Seg.linear(SECOND_SHOOT_POSE)
                        .waitAfter(WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0));
    }

    /** line[3]（constant 90° → RR 180°）+ line[4]（linear 90°→-75° → RR 180°→15°）。 */
    private static List<PathEngine.Seg> segsContinue() {
        return Arrays.asList(
                PathEngine.Seg.linearFrom(180, pedro(48, 128, 90)),
                PathEngine.Seg.linear(PARKING_SEG_START)
                        .waitAfter(WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0));
    }

    /** line[5] 停靠段（tangential）：控制点 (34,100)、(24,96)，终点 {@link #PARK_END_POSE}。 */
    private static List<PathEngine.Seg> segsParking() {
        return Collections.singletonList(
                PathEngine.Seg.tangential(PARK_END_POSE, pedroPoint(34, 100), pedroPoint(24, 96)).reverse());
    }

    /** path3.pp.json：第二发射点 → 第一发射点（3 控制点）。 */
    private static List<PathEngine.Seg> segs3ToFirstShoot() {
        return Collections.singletonList(
                PathEngine.Seg.linear(FIRST_SHOOT_POSE,
                        pedroPoint(20, 96), pedroPoint(12, 72), pedroPoint(17, 44)));
    }

    /** path3.pp.json 原路返回：第一发射点 → 第二发射点（控制点倒序）。 */
    private static List<PathEngine.Seg> segs3Back() {
        return Collections.singletonList(
                PathEngine.Seg.linear(SECOND_SHOOT_POSE,
                        pedroPoint(17, 44), pedroPoint(12, 72), pedroPoint(20, 96)));
    }

    // =====================================================================
    // 红方对外 API
    // =====================================================================

    /** 起点 → 第二发射点（line[0]+line[1]+line[2]）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShoot(), START_POSE);
    }

    /** 起点 → 第二发射点，<b>仅 line[0] 推球段沿切线向前</b>（PathOnly 专用，见 {@link #segsToSecondShootTangential()}）。 */
    public static Action buildPathToSecondShootTangential() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShootTangential(), START_POSE);
    }

    /** 第二发射点 → line[4] 终点（line[3]+line[4]）。 */
    public static Action buildPathContinue() {
        return run(SHORT_PATH_MAX_VEL, segsContinue(), SECOND_SHOOT_POSE);
    }

    /** line[5] 固定停靠段。 */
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

    /** 蓝方：第二发射点 → line[4] 终点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsContinue()), mirror(SECOND_SHOOT_POSE));
    }

    /** 蓝方：line[5] 固定停靠段。 */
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
     * <b>自适应停靠</b>：已在 line[4] 终点附近 → 走固定 line[5]；
     * 中途被计时器触发 → 外车道自适应停靠（绕开 Hive）。
     */
    public static Action buildPathParkingSmart(TeamColor c) {
        return c == TeamColor.RED
                ? smartPark(TeamColor.RED, PARK_END_POSE, segsParking(),
                        SHORT_PATH_MAX_VEL, PARKING_SEG_START)
                : smartPark(TeamColor.BLUE, PARK_END_POSE_BLUE, PathEngine.mirror(segsParking()),
                        SHORT_PATH_MAX_VEL, PARKING_SEG_START_BLUE);
    }
}
