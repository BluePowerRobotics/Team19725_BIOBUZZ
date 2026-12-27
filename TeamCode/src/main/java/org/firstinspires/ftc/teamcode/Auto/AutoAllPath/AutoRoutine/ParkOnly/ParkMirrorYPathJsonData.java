package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ParkOnly;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

import java.util.Arrays;
import java.util.List;

/**
 * {@code pathParkMirrorY.java}（曲线 + 直线两段停靠）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类逐段照抄生成文件里 {@code route(MecanumDrive)} 的 builder 调用链
 * （RR 方法、切线常量、{@code setReversed} 位置、{@code waitSeconds} 位置），点位<b>一律</b>取自
 * {@link pathParkMirrorY_waypoints#POINTS}（0 = 起点，i = 第 i 段终点），
 * 不再出现任何坐标字面量。
 *
 * <p><b>唯一例外</b>：第 1 段<b>不</b>下发 {@code setReversed(true)}（生成文件里有）。
 * 原因是本类把起点航向强制成 0°（红）/ 180°（蓝），与生成文件的 180°（红）相反，
 * 再叠 {@code reversed} 会让起始切线翻 180°、扫到墙侧 FLOWER，详见 {@link #segsMirrorY()}。
 *
 * <p><b>蓝方</b>：由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，航向 / 切线 {@code ↦ +180°}，{@code setReversed} 不变）。
 *
 * <p>路径从<b>当前位姿</b>出发构建，可与任何上游 Action 平滑拼接。
 */
public final class ParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** MirrorY 组红方起点航向 (rad)：0；蓝方沿中心对称取 180°。 */
    private static final double START_HEADING_RAD = 0.0;

    /** 红方起点（waypoints[0] 位置 + 航向 0） */
    public static final Pose2d START_POSE = startPose();
    /** 蓝方起点 = 红方起点中心对称（位置取反、航向 180°） */
    public static final Pose2d START_POSE_BLUE = startPoseBlue();

    /** 停靠路径轮速上限 (in/s)：曲线 + 直线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /** 是否按生成文件在第 1 段末尾 {@code waitSeconds(2.5)}。 */
    public static boolean WAIT_AT_SEGMENT_END = true;

    private ParkMirrorYPathJsonData() {
    }

    /**
     * 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。
     *
     * <p>[0] 起点，[1] 曲线段终点，[2] 停靠点。
     */
    private static Pose2d[] p() {
        return toFieldFrame(pathParkMirrorY_waypoints.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（航向固定 {@link #START_HEADING_RAD}）。 */
    public static Pose2d startPose() {
        Pose2d p = toFieldFrame(pathParkMirrorY_waypoints.POINTS[0]);
        return new Pose2d(p.position.x, p.position.y, START_HEADING_RAD);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称，航向随之为 180°）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /**
     * 红方 MirrorY 停靠段。
     *
     * <pre>
     *   [1] splineToSplineHeading(p[1], tan -180°)   wait 2.5
     *   [2] strafeToConstantHeading(p[2])
     * </pre>
     *
     * <p><b>第 1 段不能加 {@code .reversed()}</b>：Road Runner 的 {@code setReversed(true)} 等价于
     * {@code setTangent(当前终点航向 + 180°)}，它只改<b>下一段的起始切线</b>。生成文件
     * {@code pathParkMirrorY.java} 的起点航向是 90°（Pedro）→ 180°（实车帧），带 {@code reversed}
     * 时起始切线 = 0°，即「背对墙、朝场地内侧倒车」；而本类把起点航向强制成
     * {@link #START_HEADING_RAD} = 0°（红）/ 180°（蓝），再叠 {@code reversed} 会把起始切线
     * 再翻 180°（红 180° / 蓝 0°），样条前半段直接扫向墙侧 FLOWER
     * （红方 Scoring-Side FLOWER、蓝方 Audience-Side FLOWER），实机会撞场地图元。
     *
     * <p>去掉 {@code reversed} 后起始切线 = 起点航向（红 0° / 蓝 180°，都朝场地内侧），
     * 与生成文件预览的几何一致；红蓝仍由 {@code PathEngine.mirror} 严格中心对称
     * （{@code reversed} 恒为 {@code null}，两侧都不下发）。
     */
    private static List<Seg> segsMirrorY() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.SPLINE, p[1],
                                toFieldFrameAngle(Math.toRadians(-180.0)))
                        .waitAfter(WAIT_AT_SEGMENT_END ? 2.5 : 0.0),
                Seg.strafeTo(HeadingMode.CONSTANT, p[2], p[2].heading.toDouble()));
    }

    /**
     * 红方 MirrorY 停靠完整路径（含第 1 段末尾停顿 2.5 s）。
     *
     * <p>起点通常为 {@code HypParams.startPoseRedMirrorY}；停靠动作最终由 {@code GoToStopPose} 收尾。
     */
    public static Action buildPathRedMirrorY() {
        return run(PARK_MAX_VEL, segsMirrorY(), startPose());
    }

    /**
     * 蓝方 MirrorY 停靠完整路径（红方中心对称；镜像在帧转换之后执行）。
     *
     * <p>起点通常为 {@code HypParams.startPoseBlueMirrorY}。
     */
    public static Action buildPathBlueMirrorY() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), startPoseBlue());
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRedMirrorY() : buildPathBlueMirrorY();
    }

    /**
     * 只跑第 1 段（{@code splineToSplineHeading} → p[1]）。
     *
     * <p>供「开局立即走第一段、段末待机、比赛最后 4 s 再走第 2 段」的程序使用：
     * 段序列与 {@link #buildPathRedMirrorY()} 完全相同，只是截断到第 1 段。
     */
    public static Action buildSeg1Red() {
        return run(PARK_MAX_VEL, segsMirrorY().subList(0, 1), startPose());
    }

    /** 蓝方第 1 段（红方中心对称）。 */
    public static Action buildSeg1Blue() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()).subList(0, 1), startPoseBlue());
    }

    /** 最后一段（第 2 段 {@code strafeToConstantHeading} → p[2]），从当前实际位姿出发。 */
    public static Action buildSeg2Red() {
        return run(PARK_MAX_VEL, segsMirrorY().subList(1, 2), null);
    }

    /** 蓝方最后一段（红方中心对称），从当前实际位姿出发。 */
    public static Action buildSeg2Blue() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()).subList(1, 2), null);
    }

    /**
     * 最后一段（第 2 段），从当前实际位姿出发；若车已站在停靠点 0.5 in 内则返回空动作。
     *
     * <p>供「发射后先跑 pathShootAndParkMirrorY 到停靠点等待、最后 4 s 才补走末段」的程序使用：
     * 此时车通常已停在停靠点，直接构建会得到零长度轨迹（Road Runner 会抛异常），故先做距离判定。
     */
    public static Action buildLastSegRed() {
        return lastSegOrNoop(toFieldFrame(pathParkMirrorY_waypoints.POINTS[2]), buildSeg2Red());
    }

    /** 蓝方最后一段（红方中心对称），从当前实际位姿出发；已到位则返回空动作。 */
    public static Action buildLastSegBlue() {
        return lastSegOrNoop(mirror(toFieldFrame(pathParkMirrorY_waypoints.POINTS[2])), buildSeg2Blue());
    }

    private static Action lastSegOrNoop(Pose2d target, Action seg) {
        Pose2d cur = RobotPosition.getInstance().getPose2d();
        double d = Math.hypot(cur.position.x - target.position.x, cur.position.y - target.position.y);
        if (d < 0.5) {
            return new InstantAction(() -> { });
        }
        return seg;
    }
}
