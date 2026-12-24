package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ParkOnly;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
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
 * <p>本类只按 JSON <b>line 顺序逐条</b>声明 {@link Seg}（route + headingMode + 终点位姿 +
 * 终点切线 + reversed + waitAfterMs），由 {@link PathEngine} 直译成 Road Runner 的
 * {@code splineTo* / strafeTo*} 调用，不做贝塞尔复刻、不做采样插点。
 *
 * <p><b>蓝方</b>：由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，航向 / 切线 {@code ↦ +180°}）。
 *
 * <p>每条路径从<b>当前位姿</b>出发构建，可与任何上游 Action 平滑拼接。
 */
public final class ParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** JSON 设计起点：Pedro(62, 132.18031496, 90°) */
    /** 红方起点：JSON startPoint (62, 132.18031496)；MirrorY 系列起始航向固定为 0 rad（-90° 经 pedro() 换算）。 */
    public static final Pose2d START_POSE = pedro(62, 132.18031496, -90);
    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** line[0] 终点：Pedro(8.9, 126.1, 0°) */
    private static final Pose2d PARK_WAYPOINT_POSE = pedro(8.9, 126.1, 0);
    /** line[1] 终点（停靠点）：Pedro(8.84, 118, 0°) */
    private static final Pose2d PARK_END_POSE = pedro(8.84, 118, 0);

    /** 停靠路径轮速上限 (in/s)：line[0] 曲线 + line[1] 直线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /** 是否按 JSON 的 {@code waitAfterMs} 在 line[0] 终点停顿 2.5 s。 */
    public static boolean WAIT_AT_SEGMENT_END = true;

    private ParkMirrorYPathJsonData() {
    }

    /**
     * 红方 MirrorY 停靠段（Pedro → RR）。
     *
     * <pre>
     *   line[0] splineTo / spline  ：end(8.9, 126.1) h=0°，切线 -180°，reversed，waitAfter 2500
     *   line[1] strafeTo / constant：end(8.84, 118) h=0°，waitAfter 0
     * </pre>
     */
    private static List<Seg> segsMirrorY() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, PARK_WAYPOINT_POSE, pedroAngle(-180))
                        .reversed().waitAfter(WAIT_AT_SEGMENT_END ? 2.5 : 0.0),
                Seg.strafeTo(HeadingMode.CONSTANT, PARK_END_POSE, pedroAngle(0)));
    }

    /**
     * 红方 MirrorY 停靠完整路径 = line[0] + line[1]（含 line[0] 终点停顿 2.5 s）。
     *
     * <p>起点通常为 {@link HypParams#startPoseRedMirrorY}；
     * 终点为 RR(-46, -63.16, 90°)，与 {@link HypParams#StopPoseRedMirrorY}
     * 在数值上有偏差，停靠动作最终由 {@code GoToStopPose} 收尾。
     */
    public static Action buildPathRedMirrorY() {
        return run(PARK_MAX_VEL, segsMirrorY(), START_POSE);
    }

    /**
     * 蓝方 MirrorY 停靠完整路径（红方中心对称）。
     *
     * <p>起点通常为 {@link HypParams#startPoseBlueMirrorY}，终点 RR(46, 63.16, 270°)。
     */
    public static Action buildPathBlueMirrorY() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), START_POSE_BLUE);
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRedMirrorY() : buildPathBlueMirrorY();
    }
}
