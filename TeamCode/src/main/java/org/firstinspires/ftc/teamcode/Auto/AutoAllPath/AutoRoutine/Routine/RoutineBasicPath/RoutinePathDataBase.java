package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoRoutine.RoutineRoutes;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

import java.util.List;

/**
 * AutoAllPath 下各 {@code *PathJsonData} 类的<b>公共基类</b>，收敛原先在每个类里重复实现的
 * 四块逻辑：
 *
 * <ol>
 *   <li><b>Pedro → Road Runner 位姿换算</b>：{@link #pedro} / {@link #pedroAngle} / {@link #pedroPoint}；</li>
 *   <li><b>红 → 蓝中心对称</b>：{@link #mirror(Pose2d)}（路径段列表用 {@link PathEngine#mirror(List)}）；</li>
 *   <li><b>轨迹构建</b>：{@link #run}，统一走 {@link PathEngine}，并带上「固定起点 1 in 吸附」；</li>
 *   <li><b>速度档 / 停顿常量</b>：{@link #LONG_PATH_MAX_VEL}、{@link #SHORT_PATH_MAX_VEL}。</li>
 * </ol>
 *
 * <p>另提供 {@link #smartPark}：<b>自适应停靠</b>。正常走到末段起点时用 JSON 固定末段；
 * 若停靠在任意时刻被触发（例如 T-4 s 时还在别的路径段上），则改用外车道自适应停靠，
 * 避免固定末段的控制点从错误的起点出发而绕过 Hive / 冲出场地。
 */
public abstract class RoutinePathDataBase {

    /** 长路径轮速上限 (in/s) */
    protected static final double LONG_PATH_MAX_VEL = 54;
    /** 短路径轮速上限 (in/s) */
    protected static final double SHORT_PATH_MAX_VEL = 47;
    /** 段末停顿秒数（对应 JSON 的 3000 ms） */
    protected static final double WAIT_3000_SEC = 3.0;

    /** 固定末段的「设计起点」容差 (in)：小于该距离才允许走固定末段。 */
    public static double PARK_FIXED_START_TOLERANCE_IN = 6.0;

    protected RoutinePathDataBase() {
    }

    // =====================================================================
    // 坐标换算
    // =====================================================================

    /** Pedro 场坐标 (x, y, heading°) → Road Runner 位姿。 */
    protected static Pose2d pedro(double x, double y, double headingDeg) {
        return new Pose2d(72 - y, x - 72, pedroAngle(headingDeg));
    }

    /**
     * Pedro 角度（度）→ Road Runner 角度（弧度）：{@code heading_rr = heading_pedro + 90°}。
     *
     * <p>先按 360° 归一（JSON 里出现过 {@code endTangentDeg = -909090} 这类异常值，
     * 归一后等价于 -90°），再转弧度，避免把巨大角度带进 RR。
     */
    protected static double pedroAngle(double headingDeg) {
        double deg = (headingDeg + 90.0) % 360.0;
        if (deg > 180.0) {
            deg -= 360.0;
        } else if (deg <= -180.0) {
            deg += 360.0;
        }
        return Math.toRadians(deg);
    }

    /** Pedro 场坐标点 → Road Runner 点（用于控制点）。 */
    protected static Vector2d pedroPoint(double x, double y) {
        return new Vector2d(72 - y, x - 72);
    }

    /** 位姿中心对称：{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}。 */
    protected static Pose2d mirror(Pose2d p) {
        return new Pose2d(-p.position.x, -p.position.y, p.heading.toDouble() + Math.PI);
    }

    // =====================================================================
    // 轨迹构建
    // =====================================================================

    /**
     * 构建一条路径。
     *
     * @param fixedStart 该路径的 JSON 设计起点；用于「视觉复位后 &lt; 1 in 误差则沿用固定起点」，
     *                   传 {@code null} 表示不吸附
     */
    protected static Action run(double maxVel, List<PathEngine.Seg> segs, Pose2d fixedStart) {
        return PathEngine.build(maxVel, 0, segs, fixedStart);
    }

    /** 构建一条路径（不做起点吸附）。 */
    protected static Action run(double maxVel, List<PathEngine.Seg> segs) {
        return run(maxVel, segs, null);
    }

    // =====================================================================
    // 自适应停靠
    // =====================================================================

    /**
     * 自适应停靠：
     * <ul>
     *   <li>当前位姿距 {@code fixedSegStart}（固定末段的设计起点，一般是倒数第二段终点）
     *       &le; {@link #PARK_FIXED_START_TOLERANCE_IN} → 走 JSON 固定末段；</li>
     *   <li>否则（中途被计时器触发、或从其它路径段切过来）→
     *       {@code GoToStopPose + RoutineRoutes.outerLaneVia}，沿外车道绕开 Hive 到停靠点。</li>
     * </ul>
     *
     * @param stopPose       最终停靠位姿
     * @param fixedSegs      固定末段的段列表
     * @param fixedSegStart  固定末段的设计起点
     */
    protected static Action smartPark(TeamColor teamColor, Pose2d stopPose,
                                      List<PathEngine.Seg> fixedSegs, double maxVel,
                                      Pose2d fixedSegStart) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        double dx = current.position.x - fixedSegStart.position.x;
        double dy = current.position.y - fixedSegStart.position.y;
        if (Math.hypot(dx, dy) <= PARK_FIXED_START_TOLERANCE_IN) {
            return PathEngine.build(maxVel, 0, fixedSegs, fixedSegStart);
        }
        return new GoToStopPose(teamColor, RobotPosition.getInstance().getDrive(), stopPose,
                RoutineRoutes.outerLaneVia(teamColor, current, stopPose));
    }
}
