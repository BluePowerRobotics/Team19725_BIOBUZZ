package org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkPushGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * {@code pathShootAndPark_PushGroundBall.java}（推球 + 停靠，3 段）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类逐段照抄生成文件里 {@code route(MecanumDrive)} 的 builder 调用链
 * （RR 方法、切线常量、{@code setReversed} 位置、{@code waitSeconds} 位置），点位<b>一律</b>取自
 * {@link pathShootAndPark_PushGroundBall_waypoints#POINTS}，不再出现任何坐标字面量。
 */
public final class PushGroundBallPathJsonData extends RoutinePathDataBase {

    /** 红方起点（waypoints[0]） */
    public static final Pose2d START_POSE =
            toFieldFrame(pathShootAndPark_PushGroundBall_waypoints.POINTS[0]);
    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** 路径轮速上限 (in/s)：长路径档 */
    private static final double MAX_VEL = 54;

    /** 是否按生成文件的 {@code waitSeconds(...)} 在段末停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = true;

    private PushGroundBallPathJsonData() {
    }

    /**
     * 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。
     *
     * <p>[0] 起点，[1] 推球入口，[2] 推球结束，[3] 停靠点。
     */
    private static Pose2d[] p() {
        return toFieldFrame(pathShootAndPark_PushGroundBall_waypoints.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（供需要热切换的调用方）。 */
    public static Pose2d startPose() {
        return toFieldFrame(pathShootAndPark_PushGroundBall_waypoints.POINTS[0]);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /**
     * 红方完整路径。
     *
     * <pre>
     *   [1] splineTo(p[1], tan 180°)
     *   [2] splineTo(p[2], tan -90°)                                    wait 2.5
     *   setReversed(true); [3] splineToSplineHeading(p[3], tan 180°)
     * </pre>
     */
    private static List<Seg> segs() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, p[1], toFieldFrameAngle(Math.toRadians(180.0))),
                Seg.splineTo(HeadingMode.TANGENT, p[2], toFieldFrameAngle(Math.toRadians(-90.0)))
                        .waitAfter(WAIT_AT_SEGMENT_END ? 2.5 : 0.0),
                Seg.splineTo(HeadingMode.SPLINE, p[3], toFieldFrameAngle(Math.toRadians(180.0)))
                        .reversed());
    }

    /** 红方完整路径：推球两段 + 停靠段。 */
    public static Action buildPathRed() {
        return run(MAX_VEL, segs(), p()[0]);
    }

    /** 蓝方完整路径（红方中心对称；镜像在帧转换之后执行）。 */
    public static Action buildPathBlue() {
        return run(MAX_VEL, PathEngine.mirror(segs()), startPoseBlue());
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }

    /** 仅<b>推球段</b>（第 1 段）：前往取球点的途中先放下铲子，只跑这一段。 */
    public static Action buildPushSegOnly(TeamColor teamColor) {
        List<Seg> segs = Collections.singletonList(segs().get(0));
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs, p()[0])
                : run(MAX_VEL, PathEngine.mirror(segs), startPoseBlue());
    }

    /** 推球段之后（第 2~3 段）：继续推球并停靠；调用前先抬起铲子。 */
    public static Action buildAfterPush(TeamColor teamColor) {
        List<Seg> segs = segs().subList(1, 3);
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs)
                : run(MAX_VEL, PathEngine.mirror(segs));
    }

    /**
     * 第 1+2 段合并：推球入口 → 推球结束，一条轨迹连续跑完，<b>段间不停顿</b>
     * （不读 {@link #WAIT_AT_SEGMENT_END}，生成文件里的 {@code waitSeconds(2.5)} 一律忽略）。
     *
     * <p>首段仍做「固定起点 1 in 吸附」，与 {@link #buildPushSegOnly(TeamColor)} 一致。
     */
    public static Action buildPushTwoSegs(TeamColor teamColor) {
        List<Seg> segs = segsNoWait(0, 2);
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs, p()[0])
                : run(MAX_VEL, PathEngine.mirror(segs), startPoseBlue());
    }

    /**
     * 第 3 段（停靠路线）：推球结束 → 停靠点。
     *
     * <p>生成文件帧（Pedro 地图，{@code POINTS[2]} / {@code POINTS[3]}）经
     * {@link #toFieldFrame} 转成 RoadRunner 场坐标后的红方位姿：
     * <pre>
     *   起点 [2] 生成文件 (-56.25, -60.75, -90°) → RR ( 62.00, -57.50)，航向 0°（= 第 2 段终点切线）
     *   终点 [3] 生成文件 (-59.55,  25.25,   0°) → RR (-24.00, -60.80)，航向 90°，末切线 -90°、reversed
     * </pre>
     *
     * <p><b>必须严格从 {@code p[2]} 出发</b>：本段 {@code setReversed(true)} 在 RR 里等价于
     * {@code setTangent(起点航向 + 180°)}，若起点用实测位姿，几度的航向噪声就会把样条起始切线带偏，
     * 整段曲线走形。实测位姿与 {@code p[2]} 偏差超过
     * {@link #PARK_FIXED_START_TOLERANCE_IN} 时（例如中途被禁区脱困打断）才退回实测位姿，
     * 避免从错误起点强行追线。
     */
    public static Action buildParkSeg(TeamColor teamColor) {
        List<Seg> segs = segsNoWait(2, 3);
        boolean red = teamColor == TeamColor.RED;
        List<Seg> use = red ? segs : PathEngine.mirror(segs);
        Pose2d plannedStart = red ? p()[2] : mirror(p()[2]);
        Pose2d current = RobotPosition.getInstance().getPose2d();
        double dx = current.position.x - plannedStart.position.x;
        double dy = current.position.y - plannedStart.position.y;
        if (Math.hypot(dx, dy) <= PARK_FIXED_START_TOLERANCE_IN) {
            return PathEngine.buildFrom(plannedStart, MAX_VEL, use);
        }
        return run(MAX_VEL, use);
    }

    /** 取 {@code [from, to)} 段，并去掉段末停顿（段间不停顿）。 */
    private static List<Seg> segsNoWait(int from, int to) {
        List<Seg> all = segs();
        List<Seg> out = new ArrayList<>(to - from);
        for (int i = from; i < to; i++) {
            Seg seg = all.get(i);
            out.add(seg.waitAfterSec > 0 ? seg.waitAfter(0.0) : seg);
        }
        return out;
    }
}
