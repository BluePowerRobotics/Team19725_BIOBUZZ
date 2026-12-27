package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * {@code pathHiveDown.java}（<b>HIVE 备用路线</b>）的路线数据类。
 *
 * <p><b>唯一权威</b>：本类照抄生成文件 {@code pathHiveDown.java} 里 {@code route(MecanumDrive)}
 * 的 builder 调用链，点位取自 {@link pathHiveDown_waypoints}（0 = 起点，1 = 唯一一段的终点），
 * 不再出现任何坐标字面量；末尾追加一次<b>原地旋转 180°</b>。
 *
 * <p><b>用途</b>：开局 7 s 内没能确认「机器处于 HIVE 抬升侧」时，本路线作为备用
 * ——直线下到 HIVE 下方，到达后原地掉头 180°，再用固定参数发射。
 *
 * <p><b>航向约定</b>：与 MirrorY 组其它数据类一致，起点航向固定
 * {@link #START_HEADING_RAD}（红方 0 rad，蓝方沿中心对称取 180°）；
 * 终点航向 = 起点航向 + 180°（红方 180°、蓝方 0°）。
 */
public final class HiveDownPathJsonData extends RoutinePathDataBase {

    /** MirrorY 组红方起点航向 (rad)：0；蓝方沿中心对称取 180°。 */
    private static final double START_HEADING_RAD = 0.0;

    /** 终点原地旋转后的红方航向 (rad)：180°（= 起点航向 + 180°，蓝方经中心对称后为 0°）。 */
    private static final double END_HEADING_RAD = START_HEADING_RAD + Math.PI;

    /** 行进航向（红方，rad）：整段沿该航向直线行驶，到达终点后再原地旋转到 {@link #END_HEADING_RAD}。 */
    private static final double TRAVEL_HEADING_RAD = 0.0;

    /** 红方起点（waypoints[0] 位置 + 航向 0） */
    public static final Pose2d START_POSE = startPose();
    /** 蓝方起点 = 红方起点中心对称（位置取反、航向 180°） */
    public static final Pose2d START_POSE_BLUE = startPoseBlue();

    /** 备用路线轮速上限 (in/s)：横穿全场的长路径，走长路径档 */
    private static final double HIVE_DOWN_MAX_VEL = LONG_PATH_MAX_VEL;

    /** 生成文件该段无 {@code waitSeconds}，原地旋转段同样不停顿；本开关仅为与兄弟类对齐。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private HiveDownPathJsonData() {
    }

    /** 位姿表：生成文件帧 → 下发帧（每次构建时按当前坐标系开关重新换算）。 */
    private static Pose2d[] p() {
        return toFieldFrame(new pathHiveDown_waypoints().points);
    }

    /** 按<b>当前</b>坐标系开关实时计算的红方起点（航向固定 {@link #START_HEADING_RAD}）。 */
    public static Pose2d startPose() {
        Pose2d p = toFieldFrame(new pathHiveDown_waypoints().points[0]);
        return new Pose2d(p.position.x, p.position.y, START_HEADING_RAD);
    }

    /** 按<b>当前</b>坐标系开关实时计算的蓝方起点（红方起点中心对称，航向随之为 180°）。 */
    public static Pose2d startPoseBlue() {
        return mirror(startPose());
    }

    /** 红方 hiveDown 终点位姿（终点航向 = {@link #END_HEADING_RAD}）。 */
    public static Pose2d hiveDownEndRed() {
        Pose2d p = p()[1];
        return new Pose2d(p.position.x, p.position.y, END_HEADING_RAD);
    }

    /** 蓝方 hiveDown 终点位姿（红方中心对称）。 */
    public static Pose2d hiveDownEndBlue() {
        return mirror(hiveDownEndRed());
    }

    /**
     * 构建「直线下到 HIVE 下方 → 原地转 180°」的完整 Action。
     *
     * <p>段序列（照抄 {@code pathHiveDown.java} 的 builder 调用，末尾追加一次原地旋转）：
     * <pre>
     *   strafeToConstantHeading(p[1])   // 保持进场航向直线走到终点
     *   turnTo(终点航向)                 // 到达后原地旋转 180°（Road Runner 原生 TurnAction）
     * </pre>
     * 旋转段不追加任何 {@code waitSeconds}（等价 JSON 的 {@code waitAfterMs = 0}），
     * 到位即可发射。
     *
     * <p>起点沿用 {@code RoutinePathDataBase} / {@link PathEngine} 的「固定起点吸附」语义：
     * 当前位姿与设计起点平面距离超过 {@link PathEngine#START_SNAP_TOLERANCE_IN} 时改用实际位姿，
     * 避免里程计漂移后第一段从错误位置出发。
     */
    private static Action buildRoute(Pose2d designStart, Pose2d endPose, double travelHeading) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        Pose2d start = designStart;
        if (Math.hypot(current.position.x - designStart.position.x,
                current.position.y - designStart.position.y) > PathEngine.START_SNAP_TOLERANCE_IN) {
            start = current;
        }
        // 目标航向归一化到 [-π, π)：蓝方终点航向是「红方 180° + 180° = 360°」，归一后为 0°
        double targetHeading = Math.IEEEremainder(endPose.heading.toDouble(), 2.0 * Math.PI);
        // 行进航向固定为 travelHeading（红方 0、蓝方 π）：用线性航向插值，
        // 即使起点吸附到漂移后的实际位姿，整段也按 0 航向行驶，而不是沿用当时车头朝向。
        TrajectoryActionBuilder builder = RobotPosition.getInstance().getDrive()
                .actionBuilder(start, 0.0, HIVE_DOWN_MAX_VEL)
                .strafeToLinearHeading(endPose.position, Rotation2d.exp(travelHeading));
        // 到达终点后在原地旋转到 targetHeading（红方 π、蓝方 0°）
        double delta = Math.IEEEremainder(targetHeading - travelHeading, 2.0 * Math.PI);
        if (Math.abs(delta) > 1e-3) {
            builder = builder.turnTo(targetHeading);
        }
        return builder.build();
    }

    /** 红方 HIVE 备用路线：以航向 0 直线下到 HIVE 下方 → 终点原地旋转到 π。 */
    public static Action buildPathRed() {
        return buildRoute(startPose(), hiveDownEndRed(), TRAVEL_HEADING_RAD);
    }

    /** 蓝方 HIVE 备用路线（红方中心对称）：以航向 π 直线下到 HIVE 下方 → 终点原地旋转到 0°。 */
    public static Action buildPathBlue() {
        return buildRoute(startPoseBlue(), hiveDownEndBlue(), TRAVEL_HEADING_RAD + Math.PI);
    }

    /**
     * 反向：从 hiveDown 终点走回起点（红方）；用于「已在 HIVE 下方发射点」的情形。
     *
     * <p>起点取 {@link #hiveDownEndRed()}（位置 + 掉头后的航向 π），沿该航向直线回到
     * {@link #startPose()} 的位置（航向保持 π），末尾 {@code turnTo(START_HEADING_RAD = 0)}
     * 转回起点朝向，与正向路线完全对称。
     */
    public static Action buildPathReversedRed() {
        return buildReversedRoute(hiveDownEndRed(), startPose(), END_HEADING_RAD, START_HEADING_RAD);
    }

    /** 反向：从 hiveDown 终点走回起点（蓝方，红方中心对称）。 */
    public static Action buildPathReversedBlue() {
        return buildReversedRoute(hiveDownEndBlue(), startPoseBlue(),
                END_HEADING_RAD + Math.PI, START_HEADING_RAD + Math.PI);
    }

    /** 根据 TeamColor 一键派发反向路线。 */
    public static Action buildPathReversed(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathReversedRed() : buildPathReversedBlue();
    }

    /**
     * 反向路线构建：{@code designStart}（hiveDown 终点）→ {@code endPose} 的位置，
     * 全程按 {@code travelHeading} 行驶，到达后原地转到 {@code endHeading}。
     *
     * <p>起点沿用 {@link #buildRoute} 的「固定起点吸附」语义：当前位姿与设计起点平面距离超过
     * {@link PathEngine#START_SNAP_TOLERANCE_IN} 时改用实际位姿，便于中途续跑。
     */
    private static Action buildReversedRoute(Pose2d designStart, Pose2d endPose,
                                             double travelHeading, double endHeading) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        Pose2d start = designStart;
        if (Math.hypot(current.position.x - designStart.position.x,
                current.position.y - designStart.position.y) > PathEngine.START_SNAP_TOLERANCE_IN) {
            start = current;
        }
        double travel = Math.IEEEremainder(travelHeading, 2.0 * Math.PI);
        TrajectoryActionBuilder builder = RobotPosition.getInstance().getDrive()
                .actionBuilder(start, 0.0, HIVE_DOWN_MAX_VEL)
                .strafeToLinearHeading(endPose.position, Rotation2d.exp(travel));
        double targetHeading = Math.IEEEremainder(endHeading, 2.0 * Math.PI);
        double delta = Math.IEEEremainder(targetHeading - travel, 2.0 * Math.PI);
        if (Math.abs(delta) > 1e-3) {
            builder = builder.turnTo(targetHeading);
        }
        return builder.build();
    }

    /**
     * 第一段（仅直线，不含原地掉头）：红方。
     *
     * <p>用于「开局先下到 HIVE 下方、段末待机、最后 3.5 s 再走停靠路径」的程序，
     * 与 {@link #buildPathRed()} 的唯一区别是不追加 {@code turnTo}。
     */
    public static Action buildFirstSegRed() {
        return buildFirstSeg(startPose(), p()[1], TRAVEL_HEADING_RAD);
    }

    /** 第一段（仅直线，不含原地掉头）：蓝方中心对称。 */
    public static Action buildFirstSegBlue() {
        return buildFirstSeg(startPoseBlue(), mirror(p()[1]), TRAVEL_HEADING_RAD + Math.PI);
    }

    /** 第一段：从给定起点沿 {@code travelHeading} 直线走到 {@code endPose} 的位置，不转向。 */
    private static Action buildFirstSeg(Pose2d designStart, Pose2d endPose, double travelHeading) {
        Pose2d current = RobotPosition.getInstance().getPose2d();
        Pose2d start = designStart;
        if (Math.hypot(current.position.x - designStart.position.x,
                current.position.y - designStart.position.y) > PathEngine.START_SNAP_TOLERANCE_IN) {
            start = current;
        }
        return RobotPosition.getInstance().getDrive()
                .actionBuilder(start, 0.0, HIVE_DOWN_MAX_VEL)
                .strafeToLinearHeading(endPose.position, Rotation2d.exp(travelHeading))
                .build();
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
