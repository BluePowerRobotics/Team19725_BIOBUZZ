package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

import java.util.ArrayList;
import java.util.List;

/**
 * Pedro {@code *.pp.json} → Road Runner 轨迹的<b>直译引擎</b>：
 * <b>JSON 的每一条 line 对应一次 Road Runner builder 调用</b>，不做贝塞尔复刻、
 * 不做弧长采样、不额外插点。
 *
 * <p>JSON（v3 导出）一条 line 的字段与 RR 原语的对应关系：
 * <pre>
 *   route       headingMode   →  Road Runner 调用
 *   ─────────   ───────────   ─────────────────────────────────────────────
 *   splineTo    tangent       →  splineTo(pos, tangent)
 *   splineTo    spline        →  splineToSplineHeading(new Pose2d(pos, heading), tangent)
 *   splineTo    linear        →  splineToLinearHeading(new Pose2d(pos, heading), tangent)
 *   splineTo    constant      →  splineToConstantHeading(pos, tangent)
 *   ─────────   ───────────   ─────────────────────────────────────────────
 *   strafeTo    constant      →  strafeToConstantHeading(pos)
 *   strafeTo    linear        →  strafeToLinearHeading(pos, heading)
 *   strafeTo    spline        →  strafeToSplineHeading(pos, heading)
 *   strafeTo    tangent       →  strafeToSplineHeading(pos, tangent)
 * </pre>
 * 其中 {@code pos}/{@code heading} 来自 JSON 的 {@code endPoint}，{@code tangent} 来自
 * {@code endTangentDeg}；角度在数据类里已由 {@code RoutinePathDataBase} 换算成弧度
 * （含 Pedro → RR 的 +90°）。
 *
 * <p><b>waitAfterMs</b> → 该段末尾 {@code waitSeconds(ms / 1000.0)}；{@code waitBeforeMs} 忽略。
 *
 * <p><b>reversed</b>：车体沿路径反向行驶。JSON 的 {@code headingDeg} 已经是反向后的航向，
 * 直接用于 heading；若该段的 {@code headingMode} 为 {@code tangent}（航向 = 切线），
 * 则切线按「切线 + 180°」下发，使车头仍朝 JSON 指定的一侧。
 *
 * <p><b>不额外下发 setTangent</b>：每段都用自己的切线，段与段之间的衔接交给 Road Runner；
 * 只有在 RR 报错时才需要考虑补 setTangent。
 *
 * <p>蓝方由红方经 {@link #mirror(List)} 中心对称得到：{@code (x,y) ↦ (-x,-y)}，
 * 航向 / 切线 {@code ↦ +180°}。
 */
public final class PathEngine {

    /** JSON 的 {@code route}。 */
    public enum Route {
        /** 样条到点（曲线段）。 */
        SPLINE_TO,
        /** 直线平移到点（直线段）。 */
        STRAFE_TO
    }

    /** JSON 的 {@code headingMode}。 */
    public enum HeadingMode {
        /** 航向跟随路径切线（仅 {@link Route#SPLINE_TO} 可直接表达）。 */
        TANGENT,
        /** 保持进场航向不变（{@code strafeTo} 时 RR 无航向参数，等价 RR 的 constant heading）。 */
        CONSTANT,
        /** 航向在段内线性插值到 {@code endPoint.headingDeg}。 */
        LINEAR,
        /** 航向用五次样条插值到 {@code endPoint.headingDeg}。 */
        SPLINE
    }

    /** 起点吸附容差（in）：当前位姿与固定路径起点小于该距离时，改用固定起点。 */
    public static double START_SNAP_TOLERANCE_IN = 1.0;

    private PathEngine() {
    }

    /**
     * 一个路径段，<b>与 JSON 的一条 line 一一对应</b>。
     *
     * <p>段起点由上一段终点决定（首段为机器人当前位姿），所以这里只描述
     * 「route + headingMode + 终点位姿 + 终点切线 + 是否反向 + 段末停顿」。
     */
    public static final class Seg {
        /** JSON 的 route */
        public final Route route;
        /** JSON 的 headingMode */
        public final HeadingMode headingMode;
        /** 段终点位姿（含 JSON 的 endPoint.headingDeg） */
        public final Pose2d end;
        /** 段终点切线（弧度，JSON 的 endTangentDeg） */
        public final double endTangentRad;
        /** JSON 的 reversed：车体沿路径反向行驶 */
        public final boolean reversed;
        /** 本段结束后的停顿秒数（JSON 的 waitAfterMs）；0 表示不停顿 */
        public final double waitAfterSec;

        private Seg(Route route, HeadingMode headingMode, Pose2d end, double endTangentRad,
                    boolean reversed, double waitAfterSec) {
            this.route = route;
            this.headingMode = headingMode;
            this.end = end;
            this.endTangentRad = endTangentRad;
            this.reversed = reversed;
            this.waitAfterSec = waitAfterSec;
        }

        /** JSON {@code route = "splineTo"}。 */
        public static Seg splineTo(HeadingMode headingMode, Pose2d end, double endTangentRad) {
            return new Seg(Route.SPLINE_TO, headingMode, end, endTangentRad, false, 0);
        }

        /** JSON {@code route = "strafeTo"}。 */
        public static Seg strafeTo(HeadingMode headingMode, Pose2d end, double headingRad) {
            return new Seg(Route.STRAFE_TO, headingMode, end, headingRad, false, 0);
        }

        /** 返回「本段结束后停顿 {@code sec} 秒」的副本（JSON 的 waitAfterMs）。 */
        public Seg waitAfter(double sec) {
            return new Seg(route, headingMode, end, endTangentRad, reversed, sec);
        }

        /** 返回「本段反向行驶」的副本（JSON 的 reversed）。 */
        public Seg reversed() {
            return new Seg(route, headingMode, end, endTangentRad, true, waitAfterSec);
        }
    }

    /**
     * 把若干段渲染成一条连续 Action。
     *
     * @param maxWheelVel 本链轮速上限 (in/s)
     * @param endWaitSec  链末停顿秒数（&lt;= 0 表示不停顿）
     * @param segs        路径段列表，按行驶顺序（= JSON 的 sequence 顺序）
     */
    public static Action build(double maxWheelVel, double endWaitSec, List<Seg> segs) {
        return build(maxWheelVel, endWaitSec, segs, null);
    }

    /**
     * 把若干段渲染成一条连续 Action，支持<b>固定起点吸附</b>。
     *
     * <p>正式程序开局会做视觉复位，{@code RobotPosition} 里的位姿即复位结果。若复位位姿与
     * {@code fixedStart}（JSON 设计起点）的平面距离 &lt; {@link #START_SNAP_TOLERANCE_IN}，
     * 认为定位噪声、<b>仍用固定起点</b>构建第一段；否则用复位后的实际位姿，避免路径与真实位置脱节。
     *
     * @param fixedStart 该路径的设计起点；{@code null} 表示不吸附、一律用当前位姿
     */
    public static Action build(double maxWheelVel, double endWaitSec, List<Seg> segs,
                               Pose2d fixedStart) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        Pose2d start = current;
        if (fixedStart != null) {
            double dx = current.position.x - fixedStart.position.x;
            double dy = current.position.y - fixedStart.position.y;
            if (Math.hypot(dx, dy) < START_SNAP_TOLERANCE_IN) {
                start = fixedStart;
            }
        }
        TrajectoryActionBuilder builder = RobotPosition.getInstance().getDrive()
                .actionBuilder(start, 0.0, maxWheelVel);
        for (Seg seg : segs) {
            builder = append(builder, seg);
            if (seg.waitAfterSec > 0) {
                builder = builder.waitSeconds(seg.waitAfterSec);
            }
        }
        if (endWaitSec > 0) {
            builder = builder.waitSeconds(endWaitSec);
        }
        return builder.build();
    }

    /**
     * 红 → 蓝<b>中心对称</b>：{@code (x,y) ↦ (-x,-y)}，航向与切线 {@code ↦ +180°}。
     */
    public static List<Seg> mirror(List<Seg> red) {
        List<Seg> out = new ArrayList<>();
        for (Seg s : red) {
            Pose2d end = new Pose2d(
                    new Vector2d(-s.end.position.x, -s.end.position.y),
                    s.end.heading.toDouble() + Math.PI);
            out.add(new Seg(s.route, s.headingMode, end, s.endTangentRad + Math.PI,
                    s.reversed, s.waitAfterSec));
        }
        return out;
    }

    // =====================================================================
    // JSON line → RR builder 调用
    // =====================================================================

    private static TrajectoryActionBuilder append(TrajectoryActionBuilder b, Seg seg) {
        Vector2d pos = seg.end.position;
        double heading = seg.end.heading.toDouble();
        // 切线 = 行进方向，直接取 JSON 的 endTangentDeg，**不因 reversed 翻转**：
        // reversed 表示车体背对行进方向，这一信息已由 JSON 的 headingDeg 表达（heading ≈ 切线 + 180°），
        // 若在这里再给切线加 180°，样条末端的切线会与真实行进方向相反，路径会外鼓/绕圈。
        double tangent = seg.endTangentRad;
        if (seg.route == Route.STRAFE_TO) {
            switch (seg.headingMode) {
                case CONSTANT:
                    return b.strafeToConstantHeading(pos);
                case LINEAR:
                    return b.strafeToLinearHeading(pos, heading);
                case TANGENT:
                    return b.strafeToSplineHeading(pos, tangent);
                case SPLINE:
                default:
                    return b.strafeToSplineHeading(pos, heading);
            }
        }
        switch (seg.headingMode) {
            case CONSTANT:
                return b.splineToConstantHeading(pos, tangent);
            case LINEAR:
                return b.splineToLinearHeading(new Pose2d(pos, heading), tangent);
            case SPLINE:
                return b.splineToSplineHeading(new Pose2d(pos, heading), tangent);
            case TANGENT:
            default:
                return b.splineTo(pos, tangent);
        }
    }
}
