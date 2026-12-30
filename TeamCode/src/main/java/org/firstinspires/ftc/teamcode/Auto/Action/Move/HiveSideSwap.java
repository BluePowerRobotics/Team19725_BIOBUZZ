package org.firstinspires.ftc.teamcode.Auto.Action.Move;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.HiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.FusionLocalizer.AdaptiveEKFLocalizer;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.Vector2D;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.pathHiveDown;

/**
 * HIVE <b>换侧</b>工具：发射前若判定机器不在 HIVE 抬升侧，可沿 {@code pathHiveDown}
 * 去另一个固定发射点后重试发射。
 *
 * <p>三种情形（按当前位姿自动判别）：
 * <ol>
 *   <li>已在 {@code pathHiveDown} 起点端点 → 直接跑正向路线 {@link HiveDownPathJsonData#buildPath}；</li>
 *   <li>已在 {@code pathHiveDown} 终点（HIVE 下方发射点）→ 跑反向路线
 *       {@link HiveDownPathJsonData#buildPathReversed}；</li>
 *   <li>其它任意固定发射点 → 先用一条<b>样条</b>绕开 HIVE 矩形走到「离当前位姿最近的
 *       hiveDown 端点」，再衔接正向 / 反向 {@code pathHiveDown}（{@link SequentialAction}）。</li>
 * </ol>
 *
 * <p>样条绕行余量用 {@link #CLEARANCE_IN}：在「起点→端点」直线中点沿法向外偏
 * {@link #CLEARANCE_IN} 取一个途经点，并固定偏向<b>远离 HIVE 矩形中心</b>的一侧，
 * 从而同时避开 HIVE 与花球区；途经点再夹进场地内，避免样条甩出边框。
 *
 * <p>本类只负责「换到另一个发射点」，不改变任何发射参数；调用方在换侧后回到原来的
 * 待发射 / 瞄准状态重试即可。
 */
public final class HiveSideSwap {

    /** 绕行余量（英寸）：{@code hypot(halfWidth, halfLength + shovelFrontIn)} ≈ 15.9。 */
    public static final double CLEARANCE_IN = 15.9;

    /** 端点判定容差（英寸）：当前位姿距某端点 ≤ 本值即视为「已在该端点」。 */
    public static double EndpointToleranceIn = 12.0;

    private HiveSideSwap() {
    }

    /** 是否已在 {@code pathHiveDown} 起点端点（容差 {@link #EndpointToleranceIn}）。 */
    public static boolean isAtStartEndpoint(TeamColor team, Pose2d pose) {
        return distance(pose, startEndpoint(team)) <= EndpointToleranceIn;
    }

    /** 是否已在 HIVE 下方端点（{@code pathHiveDown} 终点，容差 {@link #EndpointToleranceIn}）。 */
    public static boolean isAtHiveEnd(TeamColor team, Pose2d pose) {
        return distance(pose, hiveEnd(team)) <= EndpointToleranceIn;
    }

    /**
     * HIVE 是否已被确认抬升到某一侧（MT1 解算成功且状态不是 MIDDLE / UNKNOWN）。
     *
     * <p>与 {@code AutoRed/BlueShootAndParkMirrorY} 的判据一致：定位器不可用一律判为
     * 「未确认」，由调用方的「只换一次」保护兜底，绝不因空指针中断整局。
     */
    public static boolean isHiveLifted() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null) {
            return false;
        }
        AdaptiveEKFLocalizer fusion = robotPosition.getFusionLocalizer();
        MT1Localizer mt1 = (fusion == null) ? null : fusion.getMT1();
        if (mt1 == null) {
            return false;
        }
        MT1Localizer.HiveState state = mt1.getHiveState();
        return mt1.isHiveEstimated()
                && state != MT1Localizer.HiveState.MIDDLE
                && state != MT1Localizer.HiveState.UNKNOWN;
    }

    /**
     * 生成「换到另一个 HIVE 发射点」的 Action。
     *
     * @param team  队伍颜色
     * @param drive 底盘（样条路线的构建入口）
     * @param from  规划起点位姿（通常传本帧的 {@code RobotPosition.getPose2d()}）
     * @return 换侧 Action；已在某个端点时只含一次 {@code pathHiveDown}
     */
    public static Action buildSwapAction(TeamColor team, MecanumDrive drive, Pose2d from) {
        Pose2d pose = (from != null) ? from : RobotPosition.getInstance().getPose2d();
        if (isAtStartEndpoint(team, pose)) {
            // 已在起点端点：沿正向路线下到 HIVE 下方发射点
            return HiveDownPathJsonData.buildPath(team);
        }
        if (isAtHiveEnd(team, pose)) {
            // 已在 HIVE 下方发射点：沿反向路线回到起点端点
            return HiveDownPathJsonData.buildPathReversed(team);
        }
        Pose2d startEnd = startEndpoint(team);
        Pose2d hiveEnd = hiveEnd(team);
        boolean toStart = distance(pose, startEnd) <= distance(pose, hiveEnd);
        Pose2d target = toStart ? startEnd : hiveEnd;
        Action approach = buildApproach(drive, pose, target, hiveRect(team));
        Action then = toStart
                ? HiveDownPathJsonData.buildPath(team)
                : HiveDownPathJsonData.buildPathReversed(team);
        return new SequentialAction(approach, then);
    }

    // ==================== 内部实现 ====================

    /** {@code pathHiveDown} 起点端点（红方 {@code startPose}，蓝方中心对称）。 */
    private static Pose2d startEndpoint(TeamColor team) {
        return (team == TeamColor.BLUE)
                ? HiveDownPathJsonData.startPoseBlue()
                : HiveDownPathJsonData.startPose();
    }

    /** {@code pathHiveDown} 终点（HIVE 下方发射点）。 */
    private static Pose2d hiveEnd(TeamColor team) {
        return (team == TeamColor.BLUE)
                ? HiveDownPathJsonData.hiveDownEndBlue()
                : HiveDownPathJsonData.hiveDownEndRed();
    }

    private static ConvexPolygon hiveRect(TeamColor team) {
        return (team == TeamColor.BLUE) ? HypParams.HiveRectBlue : HypParams.HiveRectRed;
    }

    private static double distance(Pose2d a, Pose2d b) {
        return Math.hypot(a.position.x - b.position.x, a.position.y - b.position.y);
    }

    /**
     * 从 {@code from} 到 {@code target} 的样条：中间插入一个偏出 {@link #CLEARANCE_IN}
     * 的途经点以绕开 HIVE 与花球区。
     */
    private static Action buildApproach(MecanumDrive drive, Pose2d from, Pose2d target,
                                        ConvexPolygon hiveRect) {
        Pose2d detour = detourWaypoint(from, target, hiveRect);
        TrajectoryActionBuilder builder = drive.actionBuilder(from);
        if (detour != null) {
            builder = builder.splineToLinearHeading(detour, tangent(from, detour));
        }
        Pose2d prev = (detour == null) ? from : detour;
        return builder.splineToLinearHeading(target, tangent(prev, target)).build();
    }

    /**
     * 绕行途经点：取 {@code from→to} 直线中点，沿其法向朝<b>远离 HIVE 中心</b>的一侧偏
     * {@link #CLEARANCE_IN}；两点重合时返回 {@code null}（退化为直接样条）。
     */
    private static Pose2d detourWaypoint(Pose2d from, Pose2d to, ConvexPolygon hiveRect) {
        double dx = to.position.x - from.position.x;
        double dy = to.position.y - from.position.y;
        double len = Math.hypot(dx, dy);
        if (len < 1e-6) {
            return null;
        }
        double midX = (from.position.x + to.position.x) / 2.0;
        double midY = (from.position.y + to.position.y) / 2.0;
        double nx = -dy / len;
        double ny = dx / len;
        // 偏向远离 HIVE 矩形中心（顶点均值）的一侧
        double hiveCx = 0.0;
        double hiveCy = 0.0;
        if (hiveRect != null) {
            Vector2D[] vertices = hiveRect.getVertices();
            for (Vector2D v : vertices) {
                hiveCx += v.getX();
                hiveCy += v.getY();
            }
            hiveCx /= vertices.length;
            hiveCy /= vertices.length;
        }
        double side = ((midX - hiveCx) * nx + (midY - hiveCy) * ny) >= 0 ? 1.0 : -1.0;
        double limit = HypParams.fieldHalfSizeIn - CLEARANCE_IN;
        double x = clamp(midX + side * nx * CLEARANCE_IN, -limit, limit);
        double y = clamp(midY + side * ny * CLEARANCE_IN, -limit, limit);
        // 途经点航向沿用行进方向，保证样条衔接处的车头不过度摆动
        return new Pose2d(x, y, Math.atan2(dy, dx));
    }

    /** 上一点指向本点的方向角（弧度），用作该点的样条切线。 */
    private static double tangent(Pose2d from, Pose2d to) {
        return Math.atan2(to.position.y - from.position.y, to.position.x - from.position.x);
    }

    private static double clamp(double value, double lo, double hi) {
        return Math.max(lo, Math.min(hi, value));
    }
}
