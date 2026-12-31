package org.firstinspires.ftc.teamcode.Auto.Route;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

import java.util.ArrayList;
import java.util.List;

/**
 * 段列表 → Road Runner 轨迹的<b>下发器</b>：<b>一段对应一次 Road Runner builder 调用</b>，
 * 不做贝塞尔复刻、不做弧长采样、不额外插点。
 *
 * <p>各 {@code *PathJsonData} 的段列表<b>照抄</b> Road Runner 生成文件（{@code path*.java}）
 * 里 {@code route(MecanumDrive)} 的 builder 调用链，本类只负责把
 * {@code route + headingMode + 终点位姿 + 终点切线 + setReversed + waitSeconds}
 * 还原成同样的调用序列：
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
 *   ─────────   ───────────   ─────────────────────────────────────────────
 *   turn        （不用）      →  turnTo(heading)            // 原地转向，无位移
 * </pre>
 * 其中 {@code pos}/{@code heading} 来自段终点位姿，{@code tangent} 来自 {@link Seg#endTangentRad}。
 *
 * <p><b>waitSeconds</b> → 该段末尾 {@code waitSeconds(sec)}（{@link Seg#waitAfterSec}）。
 *
 * <p><b>setReversed</b> → 该段<b>之前</b>下发 {@code setReversed(...)}（{@link Seg#reversed}）；
 * {@code null} 表示下发器不调用，Road Runner 沿用上一段的状态 —— 与生成文件里
 * 「只在需要的那一段前写 {@code setReversed(true)}」完全一致。
 *
 * <p><b>不额外下发 setTangent</b>：每段都用自己的切线，段与段之间的衔接交给 Road Runner；
 * 只有在 RR 报错时才需要考虑补 setTangent。
 *
 * <p>蓝方由红方经 {@link #mirror(List)} 中心对称得到：{@code (x,y) ↦ (-x,-y)}，
 * 航向 / 切线 {@code ↦ +180°}，{@code setReversed} 保持不变。
 */
public final class PathEngine {

    /** JSON 的 {@code route}。 */
    public enum Route {
        /** 样条到点（曲线段）。 */
        SPLINE_TO,
        /** 直线平移到点（直线段）。 */
        STRAFE_TO,
        /** 原地转向、无位移（对应生成文件的 {@code turnTo(angle)}）。 */
        TURN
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
     * 一个路径段，<b>与生成文件 {@code path*.java} 的一次 builder 调用一一对应</b>。
     *
     * <p>段起点由上一段终点决定（首段为机器人当前位姿），所以这里只描述
     * 「route + headingMode + 终点位姿 + 终点切线 + setReversed + 段末停顿」。
     */
    public static final class Seg {
        /** 段类型 */
        public final Route route;
        /** 航向模式 */
        public final HeadingMode headingMode;
        /** 段终点位姿（含航向） */
        public final Pose2d end;
        /** 段终点切线（弧度） */
        public final double endTangentRad;
        /**
         * 本段<b>之前</b>下发的 {@code setReversed(...)}：
         * {@code null} = 不下发（沿用上一段状态），{@code TRUE} / {@code FALSE} = 下发对应值。
         */
        public final Boolean reversed;
        /** 本段结束后的停顿秒数；0 表示不停顿 */
        public final double waitAfterSec;

        private Seg(Route route, HeadingMode headingMode, Pose2d end, double endTangentRad,
                    Boolean reversed, double waitAfterSec) {
            this.route = route;
            this.headingMode = headingMode;
            this.end = end;
            this.endTangentRad = endTangentRad;
            this.reversed = reversed;
            this.waitAfterSec = waitAfterSec;
        }

        /** 曲线段（对应生成文件的 {@code splineTo*}）。 */
        public static Seg splineTo(HeadingMode headingMode, Pose2d end, double endTangentRad) {
            return new Seg(Route.SPLINE_TO, headingMode, end, endTangentRad, null, 0);
        }

        /** 直线段（对应生成文件的 {@code strafeTo*}）；{@code headingRad} 仅 {@link HeadingMode#LINEAR} 使用。 */
        public static Seg strafeTo(HeadingMode headingMode, Pose2d end, double headingRad) {
            return new Seg(Route.STRAFE_TO, headingMode, end, headingRad, null, 0);
        }

        /**
         * 原地转向段（对应生成文件的 {@code turnTo(angle)}）：<b>零位移</b>，只转到
         * {@code headingRad}。位置取 {@code (0, 0)}（本段不使用位置）；
         * {@link HeadingMode} 固定 {@link HeadingMode#CONSTANT}（本段不使用航向模式）。
         */
        public static Seg turnTo(double headingRad) {
            return new Seg(Route.TURN, HeadingMode.CONSTANT,
                    new Pose2d(new Vector2d(0, 0), headingRad), headingRad, null, 0);
        }

        /** 返回「本段结束后停顿 {@code sec} 秒」的副本。 */
        public Seg waitAfter(double sec) {
            return new Seg(route, headingMode, end, endTangentRad, reversed, sec);
        }

        /** 返回「本段之前下发 {@code setReversed(true)}」的副本。 */
        public Seg reversed() {
            return new Seg(route, headingMode, end, endTangentRad, Boolean.TRUE, waitAfterSec);
        }

        /** 返回「本段之前下发 {@code setReversed(false)}」的副本。 */
        public Seg forward() {
            return new Seg(route, headingMode, end, endTangentRad, Boolean.FALSE, waitAfterSec);
        }
    }

    /**
     * 把若干段渲染成一条连续 Action。
     *
     * @param maxWheelVel 本链轮速上限 (in/s)
     * @param endWaitSec  链末停顿秒数（&lt;= 0 表示不停顿）
     * @param segs        路径段列表，按行驶顺序
     */
    public static Action build(double maxWheelVel, double endWaitSec, List<Seg> segs) {
        return build(maxWheelVel, endWaitSec, segs, null);
    }

    /**
     * 把若干段渲染成一条连续 Action，支持<b>固定起点吸附</b>。
     *
     * <p>正式程序开局会做视觉复位，{@code RobotPosition} 里的位姿即复位结果。若复位位姿与
     * {@code fixedStart}（该路径的设计起点）的平面距离 &lt; {@link #START_SNAP_TOLERANCE_IN}，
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
        return buildFrom(start, maxWheelVel, endWaitSec, segs);
    }

    /**
     * 从<b>指定起点强制</b>构建（不吸附、不读当前位姿）。
     *
     * <p>供分段路线使用：后段必须严格从设计点位（通常是上一段生成文件里的设计终点）出发。
     * 因为 Road Runner 的 {@code setReversed(true)} 等价于 {@code setTangent(起点航向 + 180°)}
     * （见库源码 {@code PathBuilder.setReversed}），若起点只取实测位姿，实测航向的几度噪声
     * 就会被放大成样条起始切线的偏差，整段曲线随之走形。
     */
    public static Action buildFrom(Pose2d fixedStart, double maxWheelVel, List<Seg> segs) {
        return buildFrom(fixedStart, maxWheelVel, 0.0, segs);
    }

    private static Action buildFrom(Pose2d start, double maxWheelVel, double endWaitSec,
                                    List<Seg> segs) {
        TrajectoryActionBuilder builder = RobotPosition.getInstance().getDrive()
                .actionBuilder(start, 0.0, maxWheelVel);
        for (Seg seg : segs) {
            // setReversed 落在该段的 builder 调用之前，与生成文件写法一致；
            // null 表示不下发，沿用上一段的状态。
            if (seg.reversed != null) {
                builder = builder.setReversed(seg.reversed);
            }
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
     * 红 → 蓝<b>中心对称</b>：{@code (x,y) ↦ (-x,-y)}，航向与切线 {@code ↦ +180°}，
     * {@code setReversed} 与段末停顿保持不变。
     *
     * <p><b>与坐标系开关的顺序</b>：全项目统一「先做帧变换、再做蓝方镜像」——
     * 即先用 {@code RoutinePathDataBase.toFieldFrame} 把生成文件坐标转到下发帧（可能 +90°），
     * 再对本方法做 180° 中心对称。两者都是绕原点的二维旋转，可交换，所以顺序不影响结果，
     * 固定顺序只为全项目一致、便于对照。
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
    // 段 → RR builder 调用
    // =====================================================================

    private static TrajectoryActionBuilder append(TrajectoryActionBuilder b, Seg seg) {
        Vector2d pos = seg.end.position;
        double heading = seg.end.heading.toDouble();
        // 切线 = 行进方向，直接取段的切线常量，**不因 reversed 翻转**：
        // reversed 表示车体背对行进方向，这一信息已由段终点航向表达（heading ≈ 切线 + 180°），
        // 若在这里再给切线加 180°，样条末端的切线会与真实行进方向相反，路径会外鼓/绕圈。
        double tangent = seg.endTangentRad;
        if (seg.route == Route.TURN) {
            // 原地转向：零位移，只改车头朝向（对应生成文件的 turnTo(angle)）
            return b.turnTo(heading);
        }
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
