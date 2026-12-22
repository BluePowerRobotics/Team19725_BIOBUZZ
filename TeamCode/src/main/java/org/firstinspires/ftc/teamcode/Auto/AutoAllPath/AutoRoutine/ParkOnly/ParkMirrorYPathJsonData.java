package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ParkOnly;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.List;

/**
 * 由 {@code Auto/AutoAllPath/AutoRoutine/ParkOnly/pathParkMirrorY.pp.json} 导出的路径数据。
 *
 * <p>该 JSON 为 <b>Pedro Pathing</b> 坐标系（原点场地左下、144×144 in），本类按
 * 与 {@link org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.Routine.AutoRoutine_PathJsonData}
 * 相同的约定转换到 Road Runner 场坐标系：
 * <pre>
 *   x_rr      = 72 - y_pedro
 *   y_rr      = x_pedro - 72
 *   heading_rr = heading_pedro + 90°
 * </pre>
 *
 * <p><b>渲染方式</b>：本类只声明「控制点 + heading 类型 + 段末停顿」，实际轨迹由
 * {@link PathEngine} 按 {@link PathEngine#USE_TYPED_SPLINE} 生成两版之一（正式版默认 4 in 弧长采样折线）。
 *
 * <p><b>蓝方</b>：由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}）。
 *
 * <p>每条路径从<b>当前位姿</b>出发构建，可与任何上游 Action 平滑拼接。
 */
public final class ParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** JSON 设计起点：Pedro(62, 132.18031496, 90°) → RR(-60.18, -10, 180°) */
    public static final Pose2d START_POSE = pedro(62, 132.18031496, 90);
    /** 蓝方起点 = 红方起点中心对称 → RR(60.18, 10, 0°) */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** 停靠路径轮速上限 (in/s)：line[0] 曲线 + line[1] 直线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /** JSON line[0].waitAfterMs = 2500，line[1].waitAfterMs = 0 */
    private static final double WAIT_2500_SEC = 2.5;

    /** 是否在 line[0] 终点停顿 2.5 s。 */
    public static boolean WAIT_AT_SEGMENT_END = true;

    private ParkMirrorYPathJsonData() {
    }

    /**
     * 红方 MirrorY 停靠段（Pedro → RR）。
     *
     * <pre>
     *   line[0] constant 0°→RR 90°：control(50,110)→(-38,-22)、control(29,123)→(-51,-43)
     *                                end(8.84,131)→(-59,-63.16)，段末停顿 2.5 s
     *   line[1] constant 0°→RR 90°：无控制点，end(8.84,118)→(-46,-63.16)
     * </pre>
     */
    private static List<PathEngine.Seg> segsMirrorY() {
        double wait = WAIT_AT_SEGMENT_END ? WAIT_2500_SEC : 0;
        return Arrays.asList(
                PathEngine.Seg.linearFrom(90,
                        new Pose2d(new Vector2d(-59, -63.16), Math.toRadians(90)),
                        new Vector2d(-38, -22), new Vector2d(-51, -43)).waitAfter(wait),
                PathEngine.Seg.linear(
                        new Pose2d(new Vector2d(-46, -63.16), Math.toRadians(90))));
    }

    /**
     * 红方 MirrorY 停靠完整路径 = line[0] + line[1]（含 line[0] 终点停顿 2.5 s）。
     *
     * <p>起点通常为 {@link HypParams#startPoseRedMirrorY}（RR (-63.18, -12, 0)），
     * 终点为 RR (-46, -63.16, 90°)，与 {@link HypParams#StopPoseRedMirrorY}
     * （(-39, -63.18, π)）在数值上有 7 in / 90° 偏差。
     */
    public static Action buildPathRedMirrorY() {
        return run(PARK_MAX_VEL, segsMirrorY(), START_POSE);
    }

    /**
     * 蓝方 MirrorY 停靠完整路径（红方中心对称）。
     *
     * <p>起点通常为 {@link HypParams#startPoseBlueMirrorY}，终点 RR (46, 63.16, 270°)。
     */
    public static Action buildPathBlueMirrorY() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), START_POSE_BLUE);
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRedMirrorY() : buildPathBlueMirrorY();
    }
}
