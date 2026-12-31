package org.firstinspires.ftc.teamcode.Auto.Route.HiveDown;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.Route.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.List;

/**
 * {@code PathHiveDown.java}（<b>HIVE 备用路线</b>）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类逐段照抄生成文件 {@link PathHiveDown} 里 {@code route(MecanumDrive)}
 * 的 builder 调用链，点位取自 {@link PathHiveDown#POINTS}（0 = 起点，3 = 终点），
 * 本类不再出现任何坐标字面量。
 *
 * <p><b>航向现状（以新生成文件为准）</b>：起点航向 -90°（生成文件帧）经 {@code toFieldFrame} 的
 * +90° 变换后为 0°（红方）/ 180°（蓝方），与旧实现「起点航向强制 0°」的结果一致，故不再强制覆写；
 * 末段 {@code strafeToLinearHeading} 把航向转到 +90°，即下发帧 180°（红方）/ 0°（蓝方），
 * 与旧实现末尾那次 {@code turnTo} 的终点航向相同 —— 新生成文件<b>没有</b> {@code turnTo}，
 * 因此不再额外追加原地掉头段。
 *
 * <p><b>用途</b>：开局 7 s 内没能确认「机器处于 HIVE 抬升侧」时，本路线作为备用
 * ——横穿场地停到 HIVE 下方发射点，再用固定参数发射。
 */
public final class HiveDownPathJsonData extends RoutinePathDataBase {

    /** 红方起点（{@code PathHiveDown.POINTS[0]}，含生成文件给出的航向） */
    public static final Pose2d START_POSE = startPose();
    /** 蓝方起点 = 红方起点中心对称（位置取反、航向 +180°） */
    public static final Pose2d START_POSE_BLUE = startPoseBlue();

    /** 备用路线轮速上限 (in/s)：横穿全场的长路径，走长路径档 */
    private static final double HIVE_DOWN_MAX_VEL = LONG_PATH_MAX_VEL;

    /**
     * 生成文件该链没有 {@code waitSeconds}，本开关不产生任何停顿；
     * 保留字段只为兼容 {@code HiveDownRoutes#setWaitAtSegmentEnd} 的既有调用。
     */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private HiveDownPathJsonData() {
    }

    /** 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。 */
    private static Pose2d[] p() {
        return toFieldFrame(PathHiveDown.POINTS);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点。 */
    public static Pose2d startPose() {
        return toFieldFrame(PathHiveDown.POINTS[0]);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /** 红方 hiveDown 终点位姿（= 生成文件末点，含它给出的航向）。 */
    public static Pose2d hiveDownEndRed() {
        return toFieldFrame(PathHiveDown.POINTS[3]);
    }

    /** 蓝方 hiveDown 终点位姿（红方中心对称）。 */
    public static Pose2d hiveDownEndBlue() {
        return mirror(hiveDownEndRed());
    }

    /**
     * 正向段序列（照抄 {@code PathHiveDown.java} 的 builder 调用）。
     *
     * <pre>
     *   [1] splineToLinearHeading(p[1], tan -90°)
     *   [2] strafeToConstantHeading(p[2])
     *   [3] strafeToLinearHeading(p[3], p[3].heading)
     * </pre>
     *
     * <p>生成文件的 {@code MinVelConstraint} 参数（26 in/s 平移 / π 角速度）不下发。
     */
    private static List<Seg> segs() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.splineTo(HeadingMode.LINEAR, p[1], toFieldFrameAngle(Math.toRadians(-90.0))),
                Seg.strafeTo(HeadingMode.CONSTANT, p[2], p[2].heading.toDouble()),
                Seg.strafeTo(HeadingMode.LINEAR, p[3], p[3].heading.toDouble()));
    }

    /**
     * 反向段序列：把 {@link #segs()} 逐段倒过来走（不新增坐标）。
     *
     * <pre>
     *   [2] strafeToLinearHeading(p[2], p[2].heading)
     *   [1] strafeToConstantHeading(p[1])
     *   [0] splineToLinearHeading(p[0], tan -90°)
     * </pre>
     */
    private static List<Seg> segsBack() {
        Pose2d[] p = p();
        return Arrays.asList(
                Seg.strafeTo(HeadingMode.LINEAR, p[2], p[2].heading.toDouble()),
                Seg.strafeTo(HeadingMode.CONSTANT, p[1], p[1].heading.toDouble()),
                Seg.splineTo(HeadingMode.LINEAR, p[0], toFieldFrameAngle(Math.toRadians(-90.0))));
    }

    /** 红方 HIVE 备用路线：起点 → 终点（航向转为 180°）。 */
    public static Action buildPathRed() {
        return run(HIVE_DOWN_MAX_VEL, segs(), startPose());
    }

    /** 蓝方 HIVE 备用路线（红方中心对称）：起点 → 终点（航向转为 0°）。 */
    public static Action buildPathBlue() {
        return run(HIVE_DOWN_MAX_VEL, PathEngine.mirror(segs()), startPoseBlue());
    }

    /** 反向：从 hiveDown 终点走回起点（红方）；用于「已在 HIVE 下方发射点」的情形。 */
    public static Action buildPathReversedRed() {
        return run(HIVE_DOWN_MAX_VEL, segsBack(), hiveDownEndRed());
    }

    /** 反向：从 hiveDown 终点走回起点（蓝方，红方中心对称）。 */
    public static Action buildPathReversedBlue() {
        return run(HIVE_DOWN_MAX_VEL, PathEngine.mirror(segsBack()), hiveDownEndBlue());
    }

    /** 根据 TeamColor 一键派发反向路线。 */
    public static Action buildPathReversed(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathReversedRed() : buildPathReversedBlue();
    }

    /**
     * 第一段（不含原地掉头）：红方。
     *
     * <p>用于「开局先下到 HIVE 下方、段末待机、最后 4 s 再走停靠路径」的程序。
     * 新生成文件<b>没有</b> {@code turnTo}，所以本方法等价于 {@link #buildPathRed()}，
     * 保留只为兼容 {@code HiveDownRoutes} / {@code FixedShootAction} 的既有调用。
     */
    public static Action buildFirstSegRed() {
        return buildPathRed();
    }

    /** 第一段（不含原地掉头）：蓝方中心对称，等价于 {@link #buildPathBlue()}。 */
    public static Action buildFirstSegBlue() {
        return buildPathBlue();
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
