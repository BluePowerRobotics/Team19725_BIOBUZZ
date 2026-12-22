package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Pedro Pathing JSON → Road Runner 轨迹的<b>统一渲染引擎</b>，提供两套实现：
 *
 * <ol>
 *   <li>{@link Mode#SPLINE_HEADING_TYPED} —— <b>区分 heading 类型</b>（语义最贴合 JSON）：
 *       <pre>
 *         tangential → splineTo(pos, 弦切线)
 *         constant   → splineToConstantHeading(pos, 弦切线)
 *         linear     → splineToLinearHeading(pose, 弦切线)
 *       </pre>
 *       「弦切线」= 该点前后两邻点连线的方向。这样切线永远顺着路径走，
 *       不会像「把航向当切线」那样在反向行驶 / 侧移段被强制掉头。</li>
 *   <li>{@link Mode#SAMPLED_4IN} —— <b>4 in 弧长采样折线</b>，按 {@code Auto/PedroPaths.md}：
 *       「采样点法（折线）与 Pedro 的贝塞尔 + 线性航向插值语义最接近」。<br>
 *       曲线按 Pedro 定义求值：{@code controlPoints 数量 + 1 = 曲线次数}
 *       （0 个 = 直线、1 个 = 二次、2 个 = 三次…），点序 {@code [起点, 控制点…, 终点]}。</li>
 * </ol>
 *
 * <p>正式版默认 {@link Mode#SAMPLED_4IN}；该类带 {@code @Config}，可在 FtcDashboard 上切换
 * {@link #USE_TYPED_SPLINE} 做两版对比。
 *
 * <p><b>关于 {@code constant}</b>：RR 的 {@code splineToConstantHeading} 是「保持进场航向不变」，
 * 而 JSON 的 constant 段会给一个<b>指定常量航向</b>，两者只在进场航向恰好相等时一致。
 * 若某 constant 段的常量航向与上一段终点航向不同（例：path3new 为 75°，而到达第二发射点是 -70°），
 * 请在数据里用 {@link Seg#linearFrom} 写「起止航向都等于该常量」来表达，让机器人在段内转到位。
 *
 * <p>蓝方由红方经 {@link #mirror(List)} 中心对称得到：{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}。
 */
@Config
public final class PathEngine {

    /** 路径渲染方式。 */
    public enum Mode {
        /** 区分 heading 类型的三套 splineTo（语义最贴合 JSON）。 */
        SPLINE_HEADING_TYPED,
        /** 按 4 in 弧长采样成 strafeToLinearHeading 折线（正式版默认）。 */
        SAMPLED_4IN
    }

    /** JSON 的 {@code heading.type}。 */
    public enum HeadingType {
        /** 航向跟随路径切线。 */
        TANGENTIAL,
        /** 航向保持进场航向不变（等价 RR splineToConstantHeading）。 */
        CONSTANT,
        /** 航向按路径进度在 [起始航向, 终点航向] 间线性插值。 */
        LINEAR
    }

    /**
     * 渲染方式开关（FtcDashboard 可实时修改）：
     * <ul>
     *   <li>{@code false}（正式版默认）→ {@link Mode#SAMPLED_4IN} 4 in 采样折线</li>
     *   <li>{@code true} → {@link Mode#SPLINE_HEADING_TYPED} 区分 heading 类型的 splineTo</li>
     * </ul>
     */
    public static boolean USE_TYPED_SPLINE = false;

    /** 当前生效的渲染方式。 */
    public static Mode mode() {
        return USE_TYPED_SPLINE ? Mode.SPLINE_HEADING_TYPED : Mode.SAMPLED_4IN;
    }

    /** 采样步长（in）。 */
    public static double SAMPLE_STEP_IN = 4.0;

    /** 贝塞尔求值 / 弧长细分的参数份数。 */
    private static final int ARC_SUBDIV = 128;

    private PathEngine() {
    }

    /**
     * 一个路径段（对应 JSON 的一条 line）。
     *
     * <p>段起点由上一段终点决定（首段为机器人当前位姿），因此这里只描述
     * 「控制点 + 终点位姿 + heading 类型」。
     */
    public static final class Seg {
        /** JSON 的 heading 类型 */
        public final HeadingType type;
        /** 控制点（不含段起点、不含段终点） */
        public final List<Vector2d> controls;
        /** 段终点位姿（含终点航向） */
        public final Pose2d end;
        /** LINEAR 插值的起始航向（度）；{@code NaN} 表示沿用进场航向 */
        public final double startHeadingDeg;
        /** 本段结束后的停顿秒数（JSON 的 waitAfterMs）；0 表示不停顿 */
        public final double waitAfterSec;

        private Seg(HeadingType type, Pose2d end, double startHeadingDeg, List<Vector2d> controls,
                    double waitAfterSec) {
            this.type = type;
            this.end = end;
            this.startHeadingDeg = startHeadingDeg;
            this.controls = controls;
            this.waitAfterSec = waitAfterSec;
        }

        /** 返回「本段结束后停顿 {@code sec} 秒」的副本。 */
        public Seg waitAfter(double sec) {
            return new Seg(type, end, startHeadingDeg, controls, sec);
        }

        /** tangential：航向跟随路径切线。 */
        public static Seg tangential(Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.TANGENTIAL, end, Double.NaN, Arrays.asList(controls), 0);
        }

        /** constant：保持进场航向（要求进场航向已等于该段常量航向）。 */
        public static Seg constant(Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.CONSTANT, end, Double.NaN, Arrays.asList(controls), 0);
        }

        /** linear：从进场航向线性插值到终点航向。 */
        public static Seg linear(Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.LINEAR, end, Double.NaN, Arrays.asList(controls), 0);
        }

        /** linear，且显式指定起始航向（用于「段内先转到常量航向再保持」）。 */
        public static Seg linearFrom(double startHeadingDeg, Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.LINEAR, end, startHeadingDeg, Arrays.asList(controls), 0);
        }
    }

    /**
     * 把若干段渲染成一条连续 Action（从机器人<b>当前位姿</b>起算）。
     *
     * @param maxWheelVel 本链轮速上限 (in/s)
     * @param endWaitSec  链末停顿秒数（&lt;= 0 表示不停顿）
     * @param segs        路径段列表，按行驶顺序
     */
    /** 起点吸附容差（in）：当前位姿与固定路径起点小于该距离时，改用固定起点。 */
    public static double START_SNAP_TOLERANCE_IN = 1.0;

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
        builder = mode() == Mode.SPLINE_HEADING_TYPED
                ? splineTyped(builder, start, segs)
                : sampled(builder, start, segs);
        if (endWaitSec > 0) {
            builder = builder.waitSeconds(endWaitSec);
        }
        return builder.build();
    }

    /**
     * 红 → 蓝<b>中心对称</b>：{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ heading + 180°}。
     */
    public static List<Seg> mirror(List<Seg> red) {
        List<Seg> out = new ArrayList<>();
        for (Seg s : red) {
            List<Vector2d> controls = new ArrayList<>();
            for (Vector2d c : s.controls) {
                controls.add(new Vector2d(-c.x, -c.y));
            }
            Pose2d end = new Pose2d(
                    new Vector2d(-s.end.position.x, -s.end.position.y),
                    s.end.heading.toDouble() + Math.PI);
            double startDeg = Double.isNaN(s.startHeadingDeg) ? Double.NaN : s.startHeadingDeg + 180.0;
            out.add(new Seg(s.type, end, startDeg, controls, s.waitAfterSec));
        }
        return out;
    }

    // =====================================================================
    // 实现一：区分 heading 类型的三套 splineTo
    // =====================================================================

    private static TrajectoryActionBuilder splineTyped(TrajectoryActionBuilder b, Pose2d start,
                                                       List<Seg> segs) {
        Pose2d cursor = start;
        for (Seg seg : segs) {
            List<Vector2d> pts = points(cursor, seg);
            int last = pts.size() - 1;
            for (int i = 1; i < last; i++) {
                b = appendTyped(b, seg, pts.get(i), chordTangent(pts, i), cursor,
                        (double) i / last, pts);
            }
            b = appendTyped(b, seg, seg.end.position, chordTangent(pts, last), cursor, 1.0, pts);
            if (seg.waitAfterSec > 0) {
                b = b.waitSeconds(seg.waitAfterSec);
            }
            cursor = seg.end;
        }
        return b;
    }

    private static TrajectoryActionBuilder appendTyped(TrajectoryActionBuilder b, Seg seg,
                                                       Vector2d pos, double tangent,
                                                       Pose2d cursor, double progress,
                                                       List<Vector2d> pts) {
        switch (seg.type) {
            case CONSTANT:
                return b.splineToConstantHeading(pos, tangent);
            case TANGENTIAL:
                return b.splineTo(pos, tangent);
            case LINEAR:
            default:
                return b.splineToLinearHeading(
                        new Pose2d(pos, headingAt(seg, cursor, progress, progress, pts)), tangent);
        }
    }

    // =====================================================================
    // 实现二：4 in 弧长采样折线
    // =====================================================================

    private static TrajectoryActionBuilder sampled(TrajectoryActionBuilder b, Pose2d start,
                                                   List<Seg> segs) {
        Pose2d cursor = start;
        for (Seg seg : segs) {
            List<Vector2d> pts = points(cursor, seg);
            for (double[] sm : sampleByArcLength(pts, SAMPLE_STEP_IN)) {
                double heading = headingAt(seg, cursor, sm[2], sm[3], pts);
                b = b.strafeToLinearHeading(new Vector2d(sm[0], sm[1]), heading);
            }
            if (seg.waitAfterSec > 0) {
                b = b.waitSeconds(seg.waitAfterSec);
            }
            cursor = seg.end;
        }
        return b;
    }

    /**
     * 该点应处的航向（弧度）。
     *
     * @param t        贝塞尔参数 0~1（TANGENTIAL 用）
     * @param arcFrac  弧长进度 0~1（LINEAR 用）
     */
    private static double headingAt(Seg seg, Pose2d cursor, double t, double arcFrac,
                                    List<Vector2d> pts) {
        switch (seg.type) {
            case CONSTANT:
                return cursor.heading.toDouble();
            case TANGENTIAL:
                return bezierTangent(pts, t);
            case LINEAR:
            default: {
                double startH = Double.isNaN(seg.startHeadingDeg)
                        ? cursor.heading.toDouble()
                        : Math.toRadians(seg.startHeadingDeg);
                double endH = seg.end.heading.toDouble();
                return startH + (endH - startH) * arcFrac;
            }
        }
    }

    // =====================================================================
    // 几何工具
    // =====================================================================

    /** 段内点序：[段起点, 控制点…, 段终点]。 */
    private static List<Vector2d> points(Pose2d cursor, Seg seg) {
        List<Vector2d> pts = new ArrayList<>();
        pts.add(cursor.position);
        pts.addAll(seg.controls);
        pts.add(seg.end.position);
        return pts;
    }

    /** 弦切线：中间点取前后邻点连线方向，端点取相邻弦方向。 */
    private static double chordTangent(List<Vector2d> pts, int i) {
        int last = pts.size() - 1;
        Vector2d from;
        Vector2d to;
        if (i <= 0) {
            from = pts.get(0);
            to = pts.get(1);
        } else if (i >= last) {
            from = pts.get(last - 1);
            to = pts.get(last);
        } else {
            from = pts.get(i - 1);
            to = pts.get(i + 1);
        }
        double dx = to.x - from.x;
        double dy = to.y - from.y;
        if (Math.abs(dx) < 1e-9 && Math.abs(dy) < 1e-9) {
            return 0.0;
        }
        return Math.atan2(dy, dx);
    }

    /**
     * 按弧长等距采样贝塞尔曲线。
     *
     * @return 每项 {x, y, 贝塞尔参数 t, 弧长进度 0~1}；末项必为段终点
     */
    private static List<double[]> sampleByArcLength(List<Vector2d> pts, double step) {
        int n = ARC_SUBDIV;
        Vector2d[] poly = new Vector2d[n + 1];
        for (int i = 0; i <= n; i++) {
            poly[i] = bezier(pts, (double) i / n);
        }
        double[] cum = new double[n + 1];
        for (int i = 1; i <= n; i++) {
            cum[i] = cum[i - 1] + Math.hypot(poly[i].x - poly[i - 1].x,
                    poly[i].y - poly[i - 1].y);
        }
        double total = cum[n];

        List<double[]> out = new ArrayList<>();
        Vector2d end = pts.get(pts.size() - 1);
        if (total < 1e-6) {
            out.add(new double[]{end.x, end.y, 1.0, 1.0});
            return out;
        }
        int j = 1;
        for (double s = step; s < total; s += step) {
            while (j < n && cum[j] < s) {
                j++;
            }
            double segLen = cum[j] - cum[j - 1];
            double f = segLen < 1e-9 ? 0.0 : (s - cum[j - 1]) / segLen;
            double t = ((double) (j - 1) + f) / n;
            Vector2d p = bezier(pts, t);
            out.add(new double[]{p.x, p.y, t, s / total});
        }
        out.add(new double[]{end.x, end.y, 1.0, 1.0});
        return out;
    }

    /** 贝塞尔求值（de Casteljau，任意次数）。 */
    private static Vector2d bezier(List<Vector2d> pts, double t) {
        int size = pts.size();
        Vector2d[] work = new Vector2d[size];
        for (int i = 0; i < size; i++) {
            work[i] = pts.get(i);
        }
        for (int r = 1; r < size; r++) {
            for (int i = 0; i < size - r; i++) {
                work[i] = new Vector2d(
                        work[i].x * (1 - t) + work[i + 1].x * t,
                        work[i].y * (1 - t) + work[i + 1].y * t);
            }
        }
        return work[0];
    }

    /** 贝塞尔一阶导数方向（弧度）；退化时回退到首末点连线方向。 */
    private static double bezierTangent(List<Vector2d> pts, double t) {
        int degree = pts.size() - 1;
        if (degree < 1) {
            return 0.0;
        }
        double x = 0;
        double y = 0;
        for (int i = 0; i <= degree - 1; i++) {
            double coeff = degree * binom(degree - 1, i)
                    * Math.pow(t, i) * Math.pow(1 - t, degree - 1 - i);
            x += coeff * (pts.get(i + 1).x - pts.get(i).x);
            y += coeff * (pts.get(i + 1).y - pts.get(i).y);
        }
        if (Math.abs(x) < 1e-9 && Math.abs(y) < 1e-9) {
            Vector2d a = pts.get(0);
            Vector2d b = pts.get(pts.size() - 1);
            return Math.atan2(b.y - a.y, b.x - a.x);
        }
        return Math.atan2(y, x);
    }

    /** 组合数 C(n, k)。 */
    private static double binom(int n, int k) {
        if (k < 0 || k > n) {
            return 0;
        }
        double r = 1;
        for (int i = 1; i <= k; i++) {
            r = r * (n - k + i) / i;
        }
        return r;
    }
}
