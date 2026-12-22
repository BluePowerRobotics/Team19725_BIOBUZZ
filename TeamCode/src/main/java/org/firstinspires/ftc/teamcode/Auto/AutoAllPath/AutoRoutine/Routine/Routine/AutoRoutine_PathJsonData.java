package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.List;

/**
 * 由 {@code path1.pp.json} 与 {@code path3new.pp.json} 导出的路径数据。
 *
 * <p>两个 JSON 均为 <b>Pedro Pathing</b> 坐标系（原点场地左下、144×144 in），按
 * {@code Auto/PedroPaths.md} 的约定在<b>构造期就转换为 Road Runner 场坐标系</b>：
 * <pre>
 *   x_rr      = 72 - y_pedro
 *   y_rr      = x_pedro - 72
 *   heading_rr = heading_pedro + 90°
 * </pre>
 *
 * <p><b>关于 {@code heading.reverse}</b>：按 {@code PedroPaths.md} 的约定，JSON 中的
 * {@code reverse} 只是「沿路径反向行驶」的元数据，headings 数值本身已经是绝对航向，
 * 因此本类<b>直接采用转换后的航向、忽略 reverse</b>。
 *
 * <p><b>渲染方式</b>：本类只声明「每段的控制点 + heading 类型」，实际轨迹由
 * {@link PathEngine} 按 {@link PathEngine#USE_TYPED_SPLINE} 生成两版之一：
 * <ul>
 *   <li>{@link PathEngine.Mode#SPLINE_HEADING_TYPED}：变径 splineTo，区分 heading 类型；</li>
 *   <li>{@link PathEngine.Mode#SAMPLED_4IN}：4 in 弧长采样折线（<b>正式版默认</b>）。</li>
 * </ul>
 *
 * <p><b>蓝方</b>：全部由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}），不存在手工抄写误差。
 */
public final class AutoRoutine_PathJsonData {

    // =====================================================================
    // 关键位姿（已从 Pedro 坐标转换为 RoadRunner 场坐标，单位英寸 / 弧度）
    // 注释中的 (x,y,headingDeg) 为 Pedro 原始值，便于与 JSON 对照。
    // =====================================================================

    /** path1.pp.json startPoint：(59, 8.81968504, 90°) */
    public static final Pose2d START_POSE =
            new Pose2d(72 - 8.81968504, 59 - 72, Math.toRadians(90 + 90));

    /** 第二发射点 = path1.pp.json line[1] 终点：(36, 115, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE =
            new Pose2d(72 - 115, 36 - 72, Math.toRadians(-70 + 90));

    /** path1.pp.json 终点 = line[4] 终点：(8.84, 96) */
    public static final Pose2d PATH_END_POSE =
            new Pose2d(72 - 96, 8.84 - 72, Math.toRadians(90));

    /** 第一发射点 = path3new.pp.json line[0] 终点：(45, 21, 75°) */
    public static final Pose2d FIRST_SHOOT_POSE =
            new Pose2d(72 - 21, 45 - 72, Math.toRadians(75 + 90));

    // ===== 蓝方：红方中心对称 (x,y) ↦ (-x,-y)，heading ↦ heading + 180° =====

    /** 蓝方起点：Pedro(85, 135.18, 270°) → RR(-63.18, 13, 0°) */
    public static final Pose2d START_POSE_BLUE =
            new Pose2d(-START_POSE.position.x, -START_POSE.position.y,
                    START_POSE.heading.toDouble() + Math.PI);

    /** 蓝方第二发射点：Pedro(108, 36, 110°) → RR(43, 36, 200°) */
    public static final Pose2d SECOND_SHOOT_POSE_BLUE =
            new Pose2d(-SECOND_SHOOT_POSE.position.x, -SECOND_SHOOT_POSE.position.y,
                    SECOND_SHOOT_POSE.heading.toDouble() + Math.PI);

    /** 蓝方停靠终点：Pedro(48, 135.16, 270°) → RR(24, 63.16, 270°) */
    public static final Pose2d PATH_END_POSE_BLUE =
            new Pose2d(-PATH_END_POSE.position.x, -PATH_END_POSE.position.y,
                    PATH_END_POSE.heading.toDouble() + Math.PI);

    /** 蓝方第一发射点：Pedro(123, 99, 255°) → RR(-51, 27, 345°) */
    public static final Pose2d FIRST_SHOOT_POSE_BLUE =
            new Pose2d(-FIRST_SHOOT_POSE.position.x, -FIRST_SHOOT_POSE.position.y,
                    FIRST_SHOOT_POSE.heading.toDouble() + Math.PI);

    /** line[1] / line[3] 终点 waitAfterMs（3000ms）对应的等待秒数 */
    private static final double WAIT_3000_SEC = 3.0;

    /**
     * 是否在每段路径终点停顿。
     * <p>PathOnly 类程序设为 {@code true}；实际程序设为 {@code false}，终点不停顿、直接接下一个 Action。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    /** 长路径速度上限 (in/s)：path3new、line[0]/line[1]/line[4] */
    private static final double LONG_PATH_MAX_VEL = 54;
    /** 短路径速度上限 (in/s)：line[2]/line[3] */
    private static final double SHORT_PATH_MAX_VEL = 47;

    private AutoRoutine_PathJsonData() {
    }

    // =====================================================================
    // path1.pp.json 各段（红方，Pedro → RR 已换算）
    // =====================================================================

    /**
     * line[0] + line[1]：起点 → 第二发射点。
     *
     * <pre>
     *   line[0] linear 90°→180°：control(44,27)→(35,-28) / control(34,37)→(35,-38) / end(24,-58.89) h=270°
     *   line[1] linear 180°→-70°：无控制点，end(36,115) = 第二发射点 h=20°
     * </pre>
     */
    private static List<PathEngine.Seg> segsToSecondShoot() {
        return Arrays.asList(
                PathEngine.Seg.linear(
                        new Pose2d(new Vector2d(24, -58.89), Math.toRadians(270)),
                        new Vector2d(45, -28), new Vector2d(35, -38)),
                PathEngine.Seg.linear(SECOND_SHOOT_POSE));
    }

    /**
     * line[2] + line[3]：第二发射点 → line[3] 终点。
     *
     * <pre>
     *   line[2] constant 90°→180°（进场航向为 20°，故用等值 linear 表达「先转到 180° 再保持」）
     *   line[3] linear 90°→-75°：无控制点，end(48,113) → RR(-41,-24) h=15°
     * </pre>
     */
    private static List<PathEngine.Seg> segsContinue() {
        return Arrays.asList(
                PathEngine.Seg.linearFrom(180,
                        new Pose2d(new Vector2d(-56, -24), Math.toRadians(180))),
                PathEngine.Seg.linear(
                        new Pose2d(new Vector2d(-41, -24), Math.toRadians(15))));
    }

    /**
     * line[4]：停靠段。tangential，控制点 (34,100)→(-28,-38)、(24,96)→(-24,-48)，终点 {@link #PATH_END_POSE}。
     */
    private static List<PathEngine.Seg> segsParking() {
        return java.util.Collections.singletonList(
                PathEngine.Seg.tangential(PATH_END_POSE,
                        new Vector2d(-28, -38), new Vector2d(-24, -48)));
    }

    // =====================================================================
    // path3new.pp.json（第二发射点 ↔ 第一发射点，往返）
    // =====================================================================

    /**
     * path3new line[0]：第二发射点 → 第一发射点。constant 75°（RR 165°），
     * 进场航向 20°，故用等值 linear 表达「先转到 165° 再保持」。
     */
    private static List<PathEngine.Seg> segs3ToFirstShoot() {
        return java.util.Collections.singletonList(
                PathEngine.Seg.linearFrom(165, FIRST_SHOOT_POSE,
                        new Vector2d(-21, -46), new Vector2d(6, -48), new Vector2d(30, -57)));
    }

    /** path3new 原路返回：第一发射点 → 第二发射点（航向 165° → 20°）。 */
    private static List<PathEngine.Seg> segs3Back() {
        return java.util.Collections.singletonList(
                PathEngine.Seg.linear(SECOND_SHOOT_POSE,
                        new Vector2d(30, -57), new Vector2d(6, -48), new Vector2d(-21, -46)));
    }

    /** 统一入口：按 {@link #WAIT_AT_SEGMENT_END} 决定链末停顿。 */
    private static Action run(double maxVel, List<PathEngine.Seg> segs) {
        return PathEngine.build(maxVel, WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0, segs);
    }

    // =====================================================================
    // 红方对外 API
    // =====================================================================

    /** 起点 → 第二发射点（line[0] + line[1]）。 */
    public static Action buildPathToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segsToSecondShoot());
    }

    /** 第二发射点 → line[3] 终点（line[2] + line[3]）。 */
    public static Action buildPathContinue() {
        return run(SHORT_PATH_MAX_VEL, segsContinue());
    }

    /** 停靠段（line[4]）。 */
    public static Action buildPathParking() {
        return run(LONG_PATH_MAX_VEL, segsParking());
    }

    /** path3new：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShoot() {
        return run(LONG_PATH_MAX_VEL, segs3ToFirstShoot());
    }

    /** path3new 原路返回：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShoot() {
        return run(LONG_PATH_MAX_VEL, segs3Back());
    }

    // =====================================================================
    // 蓝方对外 API（红方段列表中心对称）
    // =====================================================================

    /** 蓝方：起点 → 第二发射点。 */
    public static Action buildPathToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsToSecondShoot()));
    }

    /** 蓝方：第二发射点 → line[3] 终点。 */
    public static Action buildPathContinueBlue() {
        return run(SHORT_PATH_MAX_VEL, PathEngine.mirror(segsContinue()));
    }

    /** 蓝方：停靠段。 */
    public static Action buildPathParkingBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segsParking()));
    }

    /** 蓝方：第二发射点 → 第一发射点。 */
    public static Action buildPath3ToFirstShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3ToFirstShoot()));
    }

    /** 蓝方：第一发射点 → 第二发射点。 */
    public static Action buildPath3BackToSecondShootBlue() {
        return run(LONG_PATH_MAX_VEL, PathEngine.mirror(segs3Back()));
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
}
