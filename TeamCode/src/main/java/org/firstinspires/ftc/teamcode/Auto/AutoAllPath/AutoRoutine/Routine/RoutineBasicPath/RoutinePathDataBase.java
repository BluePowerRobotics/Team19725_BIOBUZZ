package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath;

import com.acmerobotics.dashboard.config.Config;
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
 *
 * <p><b>坐标系开关</b>：{@link #useGeneratedFrameAsIs}（{@code @Config}，Dashboard 可调）决定
 * 「生成文件坐标」是原样下发、还是先转换到实车场坐标系再下发，
 * 见 {@link #toFieldFrame} / {@link #toFieldFrameAngle}。
 */
@Config
public abstract class RoutinePathDataBase {

    /** 长路径轮速上限 (in/s) */
    protected static final double LONG_PATH_MAX_VEL = 54;
    /** 短路径轮速上限 (in/s) */
    protected static final double SHORT_PATH_MAX_VEL = 47;
    /** 段末停顿秒数（对应 JSON 的 3000 ms） */
    protected static final double WAIT_3000_SEC = 3.0;

    /** 固定末段的「设计起点」容差 (in)：小于该距离才允许走固定末段。 */
    public static double PARK_FIXED_START_TOLERANCE_IN = 6.0;

    /** 场地半边长 (in)：Pedro 地图 0..144 的中心是 72。 */
    protected static final double FIELD_HALF_IN = 72;
    /** {@code path*_waypoints} 居中时用的 Pedro 半场值 (in)：生成文件按 70.75 平移，比 72 少 1.25。 */
    protected static final double PEDRO_HALF_FIELD = 70.75;

    /**
     * JSON 族路线的<b>坐标系开关</b>：
     * {@code false}（默认）= 把生成文件的 Pedro 坐标换算到 RoadRunner / 实车帧；
     * {@code true} = 原样使用生成文件坐标（Pedro 居中帧，仅供对照）。
     *
     * <p><b>两种帧</b>：
     * <ul>
     *   <li><b>生成文件帧</b>（{@code path*.java} / {@code path*_waypoints.java} 的 {@code POINTS}）：
     *       Pedro 地图坐标（0..144、原点在角上）整体平移 {@link #PEDRO_HALF_FIELD} 后的居中值，
     *       即 {@code (xp - 70.75, yp - 70.75)}；</li>
     *   <li><b>RoadRunner / 实车帧</b>（{@link #pedro}、{@code HypParams}、{@code RobotPosition}）：
     *       {@code (72 - yp, xp - 72)}。</li>
     * </ul>
     *
     * <p><b>换算公式</b>（先还原 Pedro 坐标 {@code xp = x + 70.75, yp = y + 70.75}，再套官方换算）：
     * <pre>
     *   false：pos' = (72 - yp, xp - 72)     heading' = heading + 90°     tangent' = tangent + 90°
     *   true ：pos' = pos                    heading' = heading           tangent' = tangent
     * </pre>
     *
     * <p>本开关是 JSON 族路线<b>唯一的</b>帧变换入口：所有位姿 / 航向 / 切线都经
     * {@link #toFieldFrame} / {@link #toFieldFrameAngle} 下发，{@code *PathJsonData.startPose()} /
     * {@code startPoseBlue()} 也走同一开关，所以「传给 {@code Chassis} 的起点」与「首段路线起点」始终一致。
     *
     * <p><b>切换后需重跑程序</b>：开关只在构建轨迹 / 复位开始时读取一次，且部分常量（如
     * {@code START_POSE}）按类加载时机快照，Dashboard 改值后需重新 Init + Start 该 OpMode 才生效。
     */
    public static boolean useGeneratedFrameAsIs = false;

    protected RoutinePathDataBase() {
    }

    // =====================================================================
    // 生成文件帧 → 下发帧
    // =====================================================================

    /**
     * 按 {@link #useGeneratedFrameAsIs} 把<b>生成文件帧</b>的位姿转到<b>下发帧</b>。
     *
     * <p>生成文件与 {@code *_waypoints} 的点位都建立在 <b>Pedro 地图坐标</b>上（0..144、原点在角上），
     * 只是把坐标整体平移了 {@link #PEDRO_HALF_FIELD}（Pedro 半场 70.75 in）后居中；
     * 还原出 Pedro 坐标 {@code (xp, yp) = (x + 70.75, y + 70.75)} 后，再按项目统一的
     * Pedro→RoadRunner 换算 {@code (72 - yp, xp - 72)} 落到 RR 帧，航向 / 切线 {@code +90°}。
     *
     * <p>展开后即：{@code false} 时 {@code (x, y, h) ↦ (72 - y - 70.75, x + 70.75 - 72, h + 90°)}；
     * {@code true} 时原样返回（Pedro 居中帧，仅供对照）。
     */
    public static Pose2d toFieldFrame(Pose2d p) {
        if (useGeneratedFrameAsIs) {
            return p;
        }
        double xp = p.position.x + PEDRO_HALF_FIELD;
        double yp = p.position.y + PEDRO_HALF_FIELD;
        return new Pose2d(FIELD_HALF_IN - yp, xp - FIELD_HALF_IN,
                p.heading.toDouble() + Math.PI / 2);
    }

    /**
     * 按 {@link #useGeneratedFrameAsIs} 把<b>生成文件帧</b>的角度（航向 / 切线）转到<b>下发帧</b>。
     *
     * <p>false：{@code rad + 90°}；true：原样返回。
     */
    public static double toFieldFrameAngle(double rad) {
        return useGeneratedFrameAsIs ? rad : rad + Math.PI / 2;
    }

    /** 按 {@link #useGeneratedFrameAsIs} 把整张 waypoint 表转到下发帧（逐项走 {@link #toFieldFrame}）。 */
    protected static Pose2d[] toFieldFrame(Pose2d[] points) {
        Pose2d[] out = new Pose2d[points.length];
        for (int i = 0; i < points.length; i++) {
            out[i] = toFieldFrame(points[i]);
        }
        return out;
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
