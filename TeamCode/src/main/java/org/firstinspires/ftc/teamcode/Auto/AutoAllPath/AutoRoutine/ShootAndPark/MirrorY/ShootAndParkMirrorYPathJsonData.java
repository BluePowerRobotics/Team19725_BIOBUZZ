package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Collections;
import java.util.List;

/**
 * {@code pathShootAndParkMirrorY.java}（单段停靠）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类照抄生成文件 {@code pathShootAndParkMirrorY.java} 里
 * {@code route(MecanumDrive)} 的 builder 调用链，点位取自
 * {@link pathShootAndParkMirrorY_waypoints#POINTS}（0 = 起点，1 = 唯一一段的终点），
 * 不再出现任何坐标字面量。
 *
 * <p>起点一般在 {@code HypParams.startPoseRedMirrorY / startPoseBlueMirrorY}，
 * 本类的路径从<b>当前位姿</b>出发构建，可与「原地发射 → 等待」后的机器人位置平滑拼接。
 */
public final class ShootAndParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** MirrorY 组红方起点航向 (rad)：0；蓝方沿中心对称取 180°。 */
    private static final double START_HEADING_RAD = 0.0;

    /** 红方起点（waypoints[0] 位置 + 航向 0） */
    public static final Pose2d START_POSE = startPose();
    /** 蓝方起点 = 红方起点中心对称（位置取反、航向 180°） */
    public static final Pose2d START_POSE_BLUE = startPoseBlue();

    /** 停靠路径轮速上限 (in/s)：单段曲线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /** 生成文件该段无 {@code waitSeconds}，此开关仅为与兄弟类对齐；设 true 也无实际停顿。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private ShootAndParkMirrorYPathJsonData() {
    }

    /** 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。 */
    private static Pose2d[] p() {
        return toFieldFrame(pathShootAndParkMirrorY_waypoints.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（航向固定 {@link #START_HEADING_RAD}）。 */
    public static Pose2d startPose() {
        Pose2d p = toFieldFrame(pathShootAndParkMirrorY_waypoints.POINTS[0]);
        return new Pose2d(p.position.x, p.position.y, START_HEADING_RAD);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称，航向随之为 180°）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /**
     * 停靠段。
     *
     * <pre>
     *   splineToSplineHeading(p[1], tan -180°)
     * </pre>
     *
     * <p><b>不能加 {@code .reversed()}</b>（生成文件里有）：RR 的 {@code setReversed(true)} 等价于
     * {@code setTangent(当前终点航向 + 180°)}，只改下一段的起始切线；本类把起点航向强制成
     * {@link #START_HEADING_RAD} = 0°（红）/ 180°（蓝），再叠 {@code reversed} 会把起始切线
     * 再翻 180°，样条前半段贴到墙侧 FLOWER（红 Scoring-Side、蓝 Audience-Side）上。
     * 详见 {@code ParkMirrorYPathJsonData#segsMirrorY()}。
     */
    private static List<Seg> segsMirrorY() {
        return Collections.singletonList(
                Seg.splineTo(HeadingMode.SPLINE, p()[1],
                        toFieldFrameAngle(Math.toRadians(-180.0))));
    }

    /** 红方 MirrorY 单段停靠路径。 */
    public static Action buildPathRed() {
        return run(PARK_MAX_VEL, segsMirrorY(), startPose());
    }

    /** 蓝方 MirrorY 单段停靠路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), startPoseBlue());
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
