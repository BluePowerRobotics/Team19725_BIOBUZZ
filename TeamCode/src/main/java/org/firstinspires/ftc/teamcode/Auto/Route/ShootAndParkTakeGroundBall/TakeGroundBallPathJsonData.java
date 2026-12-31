package org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkTakeGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * {@code PathShootAndPark_TakeGroundBall.java}（取球 / 推球 / 去发射点 / 停靠）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类逐段照抄生成文件 {@link PathShootAndPark_TakeGroundBall} 里
 * {@code route(MecanumDrive)} 的 builder 调用链（RR 方法、切线常量、{@code setReversed} 位置、
 * {@code turnTo} 位置），点位<b>一律</b>取自 {@link PathShootAndPark_TakeGroundBall#POINTS}，
 * 本类不再出现任何坐标字面量。生成文件里的 {@code waitSeconds(3.0)} 一律<b>忽略</b>，不产生停顿段。
 */
public final class TakeGroundBallPathJsonData extends RoutinePathDataBase {

    /** 红方起点（{@code POINTS[0]}） */
    public static final Pose2d START_POSE =
            toFieldFrame(PathShootAndPark_TakeGroundBall.POINTS[0]);
    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** 路径轮速上限 (in/s)：长路径档 */
    private static final double MAX_VEL = 54;

    /**
     * 生成文件里的 {@code waitSeconds(3.0)} 已按统一规则<b>忽略</b>，本开关不再产生任何停顿；
     * 保留字段只为兼容 {@code *ShootAndParkMirrorYTakeGroundBallPathOnly} 的既有调用。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private TakeGroundBallPathJsonData() {
    }

    /**
     * 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。
     *
     * <p>[0] 起点，[1] 取球入口，[2] 推球结束，[3] 发射点，[4] 停靠点。
     */
    private static Pose2d[] p() {
        return toFieldFrame(PathShootAndPark_TakeGroundBall.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（供需要热切换的调用方）。 */
    public static Pose2d startPose() {
        return toFieldFrame(PathShootAndPark_TakeGroundBall.POINTS[0]);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /**
     * 红方完整路径。
     *
     * <pre>
     *   [1] splineTo(p[1], tan 90°)
     *   [2] splineTo(p[2], tan -909090°（≡ -90°）)
     *   [3] strafeToLinearHeading(p[3], p[3].heading)
     *   turnTo(40°)
     *   setReversed(true); [4] splineToSplineHeading(p[4], tan 180°)
     * </pre>
     */
    private static List<Seg> segs() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, p[1], toFieldFrameAngle(Math.toRadians(90.0))),
                Seg.splineTo(HeadingMode.TANGENT, p[2], toFieldFrameAngle(Math.toRadians(-909090.0))),
                Seg.strafeTo(HeadingMode.LINEAR, p[3], p[3].heading.toDouble()),
                Seg.turnTo(toFieldFrameAngle(Math.toRadians(40.0))),
                Seg.splineTo(HeadingMode.SPLINE, p[4], toFieldFrameAngle(Math.toRadians(180.0)))
                        .reversed());
    }

    /** 红方完整路径。 */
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

    /** 仅<b>取球段</b>（第 1 段）：前往取球点的途中先放下铲子，只跑这一段。 */
    public static Action buildTakeSegOnly(TeamColor teamColor) {
        List<Seg> segs = Collections.singletonList(segs().get(0));
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs, p()[0])
                : run(MAX_VEL, PathEngine.mirror(segs), startPoseBlue());
    }

    /** 取球段之后（第 2~5 段）：推球、前往发射点、原地转向并停靠；调用前先抬起铲子。 */
    public static Action buildAfterTake(TeamColor teamColor) {
        List<Seg> segs = segs().subList(1, 5);
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs)
                : run(MAX_VEL, PathEngine.mirror(segs));
    }
}
