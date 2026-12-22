package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.PushGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * 由
 * <ul>
 *   <li>{@code Auto/AutoAllPath/AutoRoutine/Routine/PushGroundBall/pathAutoRoutine-PushGroundBall.pp.json}
 *   <li>{@code Auto/AutoAllPath/AutoRoutine/Routine/Routine/path3.pp.json}
 * </ul>
 * 导出的路径数据。
 *
 * <p>坐标系转换：
 * <pre>
 *   x_rr       = 72 - y_pedro
 *   y_rr       = x_pedro - 72
 *   heading_rr = heading_pedro + 90°     （忽略 heading.reverse）
 * </pre>
 *
 * <p><b>渲染方式</b>：本类只声明「每段的控制点 + heading 类型」，实际轨迹由
 * {@link PathEngine} 按 {@link PathEngine#USE_TYPED_SPLINE} 生成两版之一：
 * <ul>
 *   <li>{@link PathEngine.Mode#SPLINE_HEADING_TYPED}：区分 heading 类型的 splineTo（弦切线）；</li>
 *   <li>{@link PathEngine.Mode#SAMPLED_4IN}：4 in 弧长采样折线（<b>正式版默认</b>）。</li>
 * </ul>
 *
 * <p><b>蓝方</b>：全部由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}）。
 *
 * <p>速度分配：
 * <ul>
 *   <li>line[0-2]（起点→第二发射点）、path3 两段走长路径档 54 in/s</li>
 *   <li>line[3] / line[4] / line[5]（第二发射点→停靠）走短路径档 47 in/s</li>
 * </ul>
 */
public final class Routine_PushGroundBall_PathJsonData {

    private static final double LONG_MAX_VEL = 54;
    private static final double SHORT_MAX_VEL = 47;

    /** 每段终点按 JSON waitAfterMs（3000ms）停顿的秒数。 */
    private static final double WAIT_SEC = 3.0;

    /** 是否在各段终点按 JSON waitAfterMs 停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private Routine_PushGroundBall_PathJsonData() {
    }

    // =====================================================================
    // pathAutoRoutine-PushGroundBall.pp.json 各段（Pedro → RR）
    //
    // 起点 Pedro(59, 8.82, 90°) → RR(63.18, -13, 180°)
    // =====================================================================

    /**
     * line[0] 推球 + line[1] 去线 + line[2] Pen Stroke：起点 → 第二发射点。
     *
     * <pre>
     * line[0] linear 90°→-90°（4 控制点）：
     *   C(59,21)→(51,-13) / C(55,29)→(43,-17) / C(34,34)→(38,-38) / C(19,40)→(32,-53)
     *   E(13.11,15)→(57,-58.89)，终点航向 RR 0°
     * line[1] linear -90°→180°（2 控制点）：
     *   C(12,20)→(52,-60) / C(50,48)→(24,2)
     *   E(13.11,48)→(24,-58.89)，终点航向 RR 270°
     * line[2] Pen Stroke linear 180°→-70°（无控制点）：
     *   E(36,115)→(-43,-36) = 第二发射点，航向 RR 20°
     * </pre>
     */
    private static List<PathEngine.Seg> segsToSecondShoot() {
        return Arrays.asList(
                PathEngine.Seg.linear(new Pose2d(new Vector2d(57, -58.89), Math.toRadians(0)),
                        new Vector2d(51, -13), new Vector2d(43, -17),
                        new Vector2d(38, -38), new Vector2d(32, -53)),
                PathEngine.Seg.linear(new Pose2d(new Vector2d(24, -58.89), Math.toRadians(270)),
                        new Vector2d(52, -60), new Vector2d(24, 2)),
                PathEngine.Seg.linear(SECOND_SHOOT_POSE));
    }

    /**
     * line[3] + line[4]：第二发射点 → line[4] 终点。
     *
     * <pre>
     * line[3] constant 90°→RR 180°（无控制点）：E(48,128)→(-56,-24)
     * line[4] linear 90°→-75°→RR 180°→15°（无控制点）：E(48,113)→(-41,-24)
     * </pre>
     */
    private static List<PathEngine.Seg> segsContinue() {
        return Arrays.asList(
                PathEngine.Seg.linearFrom(180,
                        new Pose2d(new Vector2d(-56, -24), Math.toRadians(180))),
                PathEngine.Seg.linear(new Pose2d(new Vector2d(-41, -24), Math.toRadians(15))));
    }

    /**
     * line[5] 停靠段（tangential，2 控制点）：C(34,100)→(-28,-38)、C(24,96)→(-24,-48)，
     * 终点 E(8.84,96)→(-24,-63.16)，航向 90°。
     */
    private static List<PathEngine.Seg> segsParking() {
        return Collections.singletonList(
                PathEngine.Seg.tangential(PARK_END_POSE,
                        new Vector2d(-28, -38), new Vector2d(-24, -48)));
    }

    /**
     * path3.pp.json line[0]：第二发射点 → 第一发射点（3 控制点路线）。
     * 控制点 C(20,96)→(-24,-52)、C(12,72)→(0,-60)、C(17,44)→(28,-55)；
     * 终点 E(48,24)→(48,-24)，航向 165°。
     */
    private static List<PathEngine.Seg> segs3ToFirstShoot() {
        return Collections.singletonList(
                PathEngine.Seg.linear(FIRST_SHOOT_POSE,
                        new Vector2d(-24, -52), new Vector2d(0, -60), new Vector2d(28, -55)));
    }

    /** path3.pp.json 原路返回：第一发射点 → 第二发射点（控制点倒序，航向 165° → 20°）。 */
    private static List<PathEngine.Seg> segs3Back() {
        return Collections.singletonList(
                PathEngine.Seg.linear(SECOND_SHOOT_POSE,
                        new Vector2d(28, -55), new Vector2d(0, -60), new Vector2d(-24, -52)));
    }

    /** 统一入口：按 {@link #WAIT_AT_SEGMENT_END} 决定链末停顿。 */
    private static Action run(double maxVel, List<PathEngine.Seg> segs) {
        return PathEngine.build(maxVel, WAIT_AT_SEGMENT_END ? WAIT_SEC : 0, segs);
    }

    // =====================================================================
    // 红方对外 API
    // =====================================================================

    /** 起点 → 第二发射点（line[0]+line[1]+line[2]）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_MAX_VEL, segsToSecondShoot());
    }

    /** 第二发射点 → line[4] 终点（line[3]+line[4]）。 */
    public static Action buildPathContinue() {
        return run(SHORT_MAX_VEL, segsContinue());
    }

    /** line[5] 停靠段。 */
    public static Action buildPathParking() {
        return run(SHORT_MAX_VEL, segsParking());
    }

    /** path3：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShoot() {
        return run(LONG_MAX_VEL, segs3ToFirstShoot());
    }

    /** path3 原路返回：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShoot() {
        return run(LONG_MAX_VEL, segs3Back());
    }

    // =====================================================================
    // 蓝方对外 API（红方段列表中心对称）
    // =====================================================================

    /** 蓝方：起点 → 第二发射点。 */
    public static Action buildPathToSecondShootBlue() {
        return run(LONG_MAX_VEL, PathEngine.mirror(segsToSecondShoot()));
    }

    /** 蓝方：第二发射点 → line[4] 终点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_MAX_VEL, PathEngine.mirror(segsContinue()));
    }

    /** 蓝方：line[5] 停靠段。 */
    public static Action buildPathParkingBlue() {
        return run(SHORT_MAX_VEL, PathEngine.mirror(segsParking()));
    }

    /** 蓝方：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShootBlue() {
        return run(LONG_MAX_VEL, PathEngine.mirror(segs3ToFirstShoot()));
    }

    /** 蓝方：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShootBlue() {
        return run(LONG_MAX_VEL, PathEngine.mirror(segs3Back()));
    }

    /** 根据 TeamColor 一键派发各段。 */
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

    // =====================================================================
    // 关键位姿（Pedro → RR 直接算出来，方便 OpMode 里引用）
    // =====================================================================

    /** pathAutoRoutine-PushGroundBall 起点：Pedro(59, 8.82, 90°) */
    public static final Pose2d START_POSE =
            new Pose2d(72 - 8.81968504, 59 - 72, Math.toRadians(90 + 90));

    /** 第二发射点：Pedro(36, 115, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE =
            new Pose2d(72 - 115, 36 - 72, Math.toRadians(-70 + 90));

    /** 第一发射点：Pedro(48, 24, 75°) — path3.pp.json 终点 */
    public static final Pose2d FIRST_SHOOT_POSE =
            new Pose2d(72 - 24, 48 - 72, Math.toRadians(75 + 90));

    /** 停靠段终点：Pedro(8.84, 96) */
    public static final Pose2d PARK_END_POSE =
            new Pose2d(72 - 96, 8.84 - 72, Math.toRadians(90));
}
