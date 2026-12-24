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
 *   <li>{@link Mode#SAMPLED_4IN} —— <b>4 in 弧长采样 + 样条结点</b>，按 {@code Auto/PedroPaths.md}：
 *       曲线按 Pedro 定义求值：{@code controlPoints 数量 + 1 = 曲线次数}
 *       （0 个 = 直线、1 个 = 二次、2 个 = 三次…），点序 {@code [起点, 控制点…, 终点]}；
 *       结点之间用五次样条连接，<b>整条路线是同一条轨迹，中途不停顿</b>（见 {@link #appendHeadered}）。</li>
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
        /** 区分 heading 类型的三套 splineTo（航向语义贴合 JSON；几何为近似，见 {@link Mode#PEDRO_SPLINE}）。 */
        SPLINE_HEADING_TYPED,
        /** 按 4 in 弧长采样，用样条结点连接（正式版默认）。 */
        SAMPLED_4IN,
        /**
         * 用 Road Runner 五次样条<b>复刻 Pedro 贝塞尔几何</b>：
         * 每 {@link #SPLINE_STEP_IN} 取一个<b>曲线上的点</b>作必经点，切线取该点贝塞尔导数方向。
         */
        PEDRO_SPLINE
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
     *   <li>{@code false}（正式版默认）→ {@link Mode#SAMPLED_4IN} 4 in 采样样条结点</li>
     *   <li>{@code true} → {@link Mode#SPLINE_HEADING_TYPED} 区分 heading 类型的 splineTo</li>
     * </ul>
     */
    public static boolean USE_TYPED_SPLINE = false;

    /**
     * <b>Pedro 复刻模式</b>开关（优先级高于 {@link #USE_TYPED_SPLINE}）。
     *
     * <p>{@code true} → {@link Mode#PEDRO_SPLINE}：仍用 Road Runner 的五次样条
     * （{@code splineTo*}），但必经点取自贝塞尔曲线本身、切线取贝塞尔导数，
     * 因此几何形状贴合 Pedro，而不是「把控制点当途径点」。
     */
    public static boolean USE_PEDRO_SPLINE = false;

    // ===== 段间「上一段已完成再开始下一段」开关 =====

    /**
     * 段间停稳开关。<b>默认 false = 与改动前完全一致</b>：段与段之间由 Road Runner 连续执行，
     * 只在 JSON 的 {@code waitAfterMs} 处停顿。
     *
     * <p>设为 {@code true} 后，每条路径中<b>段末速度为 0</b> 的段，其末尾插入一个 {@link SettleAction}
     * （经 {@code stopAndAdd}）：先结束当前轨迹，再实测底盘位姿变化率，确认已经停稳才进入下一段。
     * <b>段末速度非 0</b> 的段（{@link Seg#endVel(double)}）与下一段连续衔接，直接跳过该确认。
     * 三种渲染模式（采样折线 / 分类型样条 / Pedro 复刻样条）行为一致。
     */
    public static boolean WAIT_SEGMENT_SETTLED = false;

    /** 判停稳的线速度上限 (in/s)：位姿位移 ÷ 帧间隔。 */
    public static double SETTLE_MAX_LINEAR_VEL = 2.0;
    /** 判停稳的角速度上限 (rad/s)。 */
    public static double SETTLE_MAX_ANGULAR_VEL = 0.15;
    /** 需连续低于上述阈值的时长 (s)，用于滤掉单帧噪声。 */
    public static double SETTLE_STILL_SEC = 0.10;
    /** 兜底超时 (s)：到时间即使未停稳也放行，避免定位异常导致整段卡死。 */
    public static double SETTLE_TIMEOUT_SEC = 1.5;

    /** 当前生效的渲染方式。 */
    public static Mode mode() {
        if (USE_PEDRO_SPLINE) {
            return Mode.PEDRO_SPLINE;
        }
        return USE_TYPED_SPLINE ? Mode.SPLINE_HEADING_TYPED : Mode.SAMPLED_4IN;
    }

    /** 采样步长（in）。 */
    public static double SAMPLE_STEP_IN = 4.0;

    /**
     * Pedro 复刻模式的样条必经点间距（in）。
     *
     * <p>越小越贴合原贝塞尔但样条段数越多；10 in 时相对原曲线的弓高误差约 0.05 in。
     */
    public static double SPLINE_STEP_IN = 10.0;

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
        /** JSON 的 heading.reverse：车体沿路径<b>反向</b>行驶（航向 = 切线 + 180°），仅 TANGENTIAL 有意义 */
        public final boolean reverse;
        /**
         * 段末速度 (in/s)，默认 {@code 0}。
         *
         * <p>为 {@code 0} 表示该段走完会停下，此时才受 {@link #WAIT_SEGMENT_SETTLED} 的停稳确认约束；
         * <b>非 0</b> 表示该段与下一段连续衔接、直接接下一段，<b>不受该开关影响</b>。
         */
        public final double endVel;

        private Seg(HeadingType type, Pose2d end, double startHeadingDeg, List<Vector2d> controls,
                    double waitAfterSec, boolean reverse) {
            this(type, end, startHeadingDeg, controls, waitAfterSec, reverse, 0.0);
        }

        private Seg(HeadingType type, Pose2d end, double startHeadingDeg, List<Vector2d> controls,
                    double waitAfterSec, boolean reverse, double endVel) {
            this.type = type;
            this.end = end;
            this.startHeadingDeg = startHeadingDeg;
            this.controls = controls;
            this.waitAfterSec = waitAfterSec;
            this.reverse = reverse;
            this.endVel = endVel;
        }

        /** 返回「段末速度为 {@code vel} (in/s)」的副本；非 0 时跳过段间停稳确认。 */
        public Seg endVel(double vel) {
            return new Seg(type, end, startHeadingDeg, controls, waitAfterSec, reverse, vel);
        }

        /** 返回「本段结束后停顿 {@code sec} 秒」的副本。 */
        public Seg waitAfter(double sec) {
            return new Seg(type, end, startHeadingDeg, controls, sec, reverse, endVel);
        }

        /**
         * 返回「本段反向行驶」的副本：TANGENTIAL 段的航向变成切线 + 180°。
         *
         * <p>对应 JSON 的 {@code heading.reverse = true}。CONSTANT / LINEAR 的航向本身就是绝对值，
         * 不受 reverse 影响。
         */
        public Seg reverse() {
            return new Seg(type, end, startHeadingDeg, controls, waitAfterSec, true, endVel);
        }

        /** tangential：航向跟随路径切线。 */
        public static Seg tangential(Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.TANGENTIAL, end, Double.NaN, Arrays.asList(controls), 0, false);
        }

        /** constant：保持进场航向（要求进场航向已等于该段常量航向）。 */
        public static Seg constant(Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.CONSTANT, end, Double.NaN, Arrays.asList(controls), 0, false);
        }

        /** linear：从进场航向线性插值到终点航向。 */
        public static Seg linear(Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.LINEAR, end, Double.NaN, Arrays.asList(controls), 0, false);
        }

        /** linear，且显式指定起始航向（用于「段内先转到常量航向再保持」）。 */
        public static Seg linearFrom(double startHeadingDeg, Pose2d end, Vector2d... controls) {
            return new Seg(HeadingType.LINEAR, end, startHeadingDeg, Arrays.asList(controls), 0, false);
        }
    }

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
        switch (mode()) {
            case SPLINE_HEADING_TYPED:
                builder = splineTyped(builder, start, segs);
                break;
            case PEDRO_SPLINE:
                builder = pedroSpline(builder, start, segs);
                break;
            case SAMPLED_4IN:
            default:
                builder = sampled(builder, start, segs);
                break;
        }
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
            out.add(new Seg(s.type, end, startDeg, controls, s.waitAfterSec, s.reverse, s.endVel));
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
            if (isZeroLength(pts)) {
                b = turnInPlace(b, cursor, seg.end);
            } else {
                int last = pts.size() - 1;
                Vector2d lastPos = cursor.position;
                double lastHeading = cursor.heading.toDouble();
                for (int i = 1; i < last; i++) {
                    Vector2d p = pts.get(i);
                    double progress = chordProgress(pts, i);
                    double tangent = chordTangent(pts, i);
                    double heading = headingFor(seg, tangent, progress, progress, pts, cursor);
                    if (isSameSpot(p, lastPos) && isSameAngle(heading, lastHeading)) {
                        continue;
                    }
                    b = appendHeadered(b, seg, p, tangent, heading);
                    lastPos = p;
                    lastHeading = heading;
                }
                double endTangent = chordTangent(pts, last);
                double endHeading = headingFor(seg, endTangent, 1.0, 1.0, pts, cursor);
                if (!(isSameSpot(seg.end.position, lastPos) && isSameAngle(endHeading, lastHeading))) {
                    b = appendHeadered(b, seg, seg.end.position, endTangent, endHeading);
                }
            }
            if (WAIT_SEGMENT_SETTLED && seg.endVel <= 0.0 && !isZeroLength(pts)) {
                b = b.stopAndAdd(new SettleAction());
            }
            if (seg.waitAfterSec > 0) {
                b = b.waitSeconds(seg.waitAfterSec);
            }
            cursor = seg.end;
        }
        return b;
    }

    // =====================================================================
    // 实现三：用 RR 五次样条复刻 Pedro 贝塞尔几何
    // =====================================================================

    /**
     * 与 {@link #splineTyped} 的关键差别：<b>不让样条穿过贝塞尔的控制点</b>。
     *
     * <p>Pedro 的控制点是贝塞尔<b>引力点</b>，曲线并不经过它们；若直接把控制点当
     * {@code splineTo} 的必经点，曲线会被拽向控制点而明显鼓出。本实现改为在贝塞尔上
     * 等弧长取点（每 {@link #SPLINE_STEP_IN} 一个），并以该点的贝塞尔一阶导数方向作为样条切线，
     * 这样经过的点全部落在原曲线上、切线也与原曲线同向。
     */
    private static TrajectoryActionBuilder pedroSpline(TrajectoryActionBuilder b, Pose2d start,
                                                       List<Seg> segs) {
        Pose2d cursor = start;
        for (Seg seg : segs) {
            List<Vector2d> pts = points(cursor, seg);
            if (isZeroLength(pts)) {
                b = turnInPlace(b, cursor, seg.end);
            } else {
                b = splineKnots(b, seg, cursor, pts, SPLINE_STEP_IN);
            }
            if (WAIT_SEGMENT_SETTLED && seg.endVel <= 0.0 && !isZeroLength(pts)) {
                b = b.stopAndAdd(new SettleAction());
            }
            if (seg.waitAfterSec > 0) {
                b = b.waitSeconds(seg.waitAfterSec);
            }
            cursor = seg.end;
        }
        return b;
    }

    /**
     * 沿 {@code pts} 等弧长每 {@code step} 取一个点作为样条<b>结点</b>，切线取贝塞尔一阶导数。
     *
     * <p>结点落在原曲线上、切线与原曲线同向，因此生成的样条几乎与贝塞尔重合，
     * 且相邻结点之间由五次样条平滑连接，<b>不会出现折线拐点</b>。
     */
    private static TrajectoryActionBuilder splineKnots(TrajectoryActionBuilder b, Seg seg,
                                                       Pose2d cursor, List<Vector2d> pts,
                                                       double step) {
        Vector2d lastPos = cursor.position;
        double lastHeading = cursor.heading.toDouble();
        for (double[] sm : sampleByArcLength(pts, step)) {
            Vector2d p = new Vector2d(sm[0], sm[1]);
            double heading = headingAt(seg, cursor, sm[2], sm[3], pts);
            if (isSameSpot(p, lastPos) && isSameAngle(heading, lastHeading)) {
                continue;
            }
            b = appendHeadered(b, seg, p, bezierTangent(pts, sm[2]), heading);
            lastPos = p;
            lastHeading = heading;
        }
        return b;
    }

    /**
     * 按 heading 类型追加一个样条点（切线、航向均已给定）。
     *
     * <p><b>为什么 LINEAR 必须用 {@code splineToSplineHeading}</b>：Road Runner 只有在
     * <b>位置 C¹ 且航向 C² 连续</b>时才会把整条路放进<b>同一条轨迹</b>；一旦某结点不连续，
     * 它会在这里<b>断成一条新轨迹</b>，而每条轨迹的首尾速度都等于 {@code beginEndVel}（这里为 0），
     * 于是机器人会在该结点<b>完全停住再重新加速</b>。
     * <ul>
     *   <li>{@code splineToLinearHeading}：段内航向是「线性插值」，角速度 = Δθ/Δs。相邻结点
     *       Δθ/Δs 一般不等 → 航向一阶导不连续 → <b>每个 4 in 结点都断一次</b>（实测 23 个结点
     *       断成 18 条轨迹，总时长 11.0 s，而连续时只需 4.1 s），实机表现就是「走走停停」。</li>
     *   <li>{@code splineToSplineHeading}：航向用五次样条插值，结点处<b>航向值、角速度、角加速度
     *       都连续</b>，全程只有 1 条轨迹，结点处不停顿。</li>
     * </ul>
     * {@code splineTo}（航向=切线）与 {@code splineToConstantHeading}（航向恒定）本身连续，
     * 保持原写法。
     */
    private static TrajectoryActionBuilder appendHeadered(TrajectoryActionBuilder b, Seg seg,
                                                          Vector2d pos, double tangent,
                                                          double heading) {
        switch (seg.type) {
            case CONSTANT:
                return b.splineToConstantHeading(pos, tangent);
            case TANGENTIAL:
                // 航向随切线变化 → 必须用样条航向，否则每个结点都会断轨迹；
                // reverse 段车体背对行进方向，航向取切线 + 180°
                return seg.reverse
                        ? b.splineToSplineHeading(new Pose2d(pos, tangent + Math.PI), tangent)
                        : b.splineTo(pos, tangent);
            case LINEAR:
            default:
                return b.splineToSplineHeading(new Pose2d(pos, heading), tangent);
        }
    }

    // =====================================================================
    // 实现二：4 in 弧长采样折线
    // =====================================================================

    /**
     * 4 in 采样模式。
     *
     * <p><b>所有段统一用样条结点连接</b>（曲线段 4 in 一个结点，直线段只有终点一个结点），
     * 结点切线取贝塞尔导数 / 弦方向，航向类型交给 {@link #appendHeadered}。
     *
     * <p>直线段<b>仍然几何精确笔直</b>：起点、终点、两端切线共线时，五次样条退化为直线。
     * 之前直线段用 {@code strafeToLinearHeading}，它内部会调用 {@code setTangent} 把切线
     * <b>重置</b>成弦方向；只要上一段末切线与之不同，Road Runner 就会在这里<b>断成新轨迹</b>
     * （首尾速度 0）→ 停车。改用样条后，段与段之间位置 C¹、航向 C² 连续，
     * <b>整条路线只有 1 条轨迹，中途不再停顿</b>。
     *
     * <p>整条链的<b>首段是直线</b>时，先 {@code setTangent(弦方向)} 把起始切线对齐
     * （此时还没有任何段，不会产生额外轨迹），保证第一段也是精确直线。
     */
    private static TrajectoryActionBuilder sampled(TrajectoryActionBuilder b, Pose2d start,
                                                   List<Seg> segs) {
        Pose2d cursor = start;
        boolean firstSeg = true;
        for (Seg seg : segs) {
            List<Vector2d> pts = points(cursor, seg);
            if (isZeroLength(pts)) {
                b = turnInPlace(b, cursor, seg.end);
            } else if (seg.controls.isEmpty()) {
                double chord = chordTangent(pts, 1);
                double heading = headingAt(seg, cursor, 1.0, 1.0, pts);
                if (firstSeg) {
                    b = b.setTangent(chord);
                }
                if (!(isSameSpot(seg.end.position, cursor.position)
                        && isSameAngle(heading, cursor.heading.toDouble()))) {
                    b = appendHeadered(b, seg, seg.end.position, chord, heading);
                }
            } else {
                b = splineKnots(b, seg, cursor, pts, SAMPLE_STEP_IN);
            }
            if (WAIT_SEGMENT_SETTLED && seg.endVel <= 0.0 && !isZeroLength(pts)) {
                b = b.stopAndAdd(new SettleAction());
            }
            if (seg.waitAfterSec > 0) {
                b = b.waitSeconds(seg.waitAfterSec);
            }
            cursor = seg.end;
            firstSeg = false;
        }
        return b;
    }

    /**
     * 零长度段的处理：位置不变，只在航向不同时做<b>原地转向</b>；航向也相同则完全跳过。
     *
     * <p>避免向 Road Runner 提交「起点＝终点」的空轨迹（部分版本会抛
     * {@code IllegalArgumentException} 或除零）。
     */
    private static TrajectoryActionBuilder turnInPlace(TrajectoryActionBuilder b, Pose2d cursor,
                                                       Pose2d end) {
        if (isSameAngle(end.heading.toDouble(), cursor.heading.toDouble())) {
            return b;
        }
        return b.strafeToLinearHeading(end.position, end.heading.toDouble());
    }

    /**
     * 该点航向：TANGENTIAL 直接由<b>本次实际下发的切线</b>推出（含 reverse 的 +180°），
     * 其余类型交给 {@link #headingAt}。这样「切线」与「航向」始终自洽，
     * 不会出现切线取弦方向、航向却取贝塞尔导数的情况。
     */
    private static double headingFor(Seg seg, double tangent, double t, double arcFrac,
                                     List<Vector2d> pts, Pose2d cursor) {
        if (seg.type == HeadingType.TANGENTIAL) {
            return tangent + (seg.reverse ? Math.PI : 0.0);
        }
        return headingAt(seg, cursor, t, arcFrac, pts);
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
                // reverse：车体沿路径反向行驶，航向 = 切线 + 180°
                return bezierTangent(pts, t) + (seg.reverse ? Math.PI : 0.0);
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
     * 第 {@code i} 个点处的<b>弦长进度</b> 0~1（累计折线长度占比）。
     *
     * <p>Pedro 的 linear heading 是按<b>弧长进度</b>插值的，因此不能用点序号占比。
     */
    private static double chordProgress(List<Vector2d> pts, int i) {
        double total = 0;
        double acc = 0;
        for (int k = 1; k < pts.size(); k++) {
            double len = Math.hypot(pts.get(k).x - pts.get(k - 1).x,
                    pts.get(k).y - pts.get(k - 1).y);
            total += len;
            if (k <= i) {
                acc += len;
            }
        }
        return total < 1e-9 ? 1.0 : acc / total;
    }

    /** 位置判等容差（in）：小于此值视为同一点，用于跳过零长度段 / 重复采样点。 */
    private static final double SAME_POS_EPS = 1e-3;
    /** 航向判等容差（rad）。 */
    private static final double SAME_ANG_EPS = 1e-4;

    private static boolean isSameSpot(Vector2d a, Vector2d b) {
        return Math.hypot(a.x - b.x, a.y - b.y) < SAME_POS_EPS;
    }

    /** 角度判等（先归一到 (-π, π] 再比，避免 ±2π 误判）。 */
    private static boolean isSameAngle(double a, double b) {
        double d = a - b;
        return Math.abs(Math.atan2(Math.sin(d), Math.cos(d))) < SAME_ANG_EPS;
    }

    /** 段几何长度是否为 0（含仅有控制点抖动、首末点重合的情形）。 */
    private static boolean isZeroLength(List<Vector2d> pts) {
        for (int i = 1; i < pts.size(); i++) {
            if (!isSameSpot(pts.get(i - 1), pts.get(i))) {
                return false;
            }
        }
        return true;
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
