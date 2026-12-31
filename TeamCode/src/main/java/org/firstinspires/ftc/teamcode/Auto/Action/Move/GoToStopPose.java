package org.firstinspires.ftc.teamcode.Auto.Action.Move;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;

import java.util.List;

/**
 * 停车Action：前往 StopPose 并停车。
 *
 * <p><b>自适应停靠</b>：停靠在任意时刻触发，起点为当前位姿，途经点在运行时算出
 * （{@link HiveRoutePlanner#waypoints} 绕 Hive，或调用方给定的固定途径点）。
 *
 * <p>全部路段（起点 → 各途径点 → 停靠点）<b>统一用五次样条 {@code splineToLinearHeading}
 * 连接</b>，切线取「上一点 → 本点」连线的方向，航向从当前航向线性插值到目标航向，
 * 因此转弯过渡连续、不会出现直线段之间的折角。
 *
 * <p>未给队伍颜色时退化为单段直线（仅测试场景使用）。
 */
public class GoToStopPose implements Action {
    /** null 表示已在停靠点、无需移动（避免零长度段产生 NaN 切线）。 */
    private final Action trajectoryAction;

    /** 单段直线版本（无 Hive 绕行，仅用于无队伍颜色的测试场景）。 */
    public GoToStopPose(MecanumDrive drive, Pose2d stopPose) {
        Pose2d currentPose = RobotPosition.getInstance().getPose2d();
        this.trajectoryAction = samePosition(currentPose, stopPose)
                ? null
                : drive.actionBuilder(currentPose)
                        .strafeToLinearHeading(stopPose.position, stopPose.heading.toDouble())
                        .build();
    }

    /** 带 Hive 绕行的版本：沿外侧车道绕开 Hive 矩形后前往 StopPose（全程样条）。 */
    public GoToStopPose(TeamColor teamColor, MecanumDrive drive, Pose2d stopPose) {
        Pose2d currentPose = RobotPosition.getInstance().getPose2d();
        this.trajectoryAction = splineRoute(
                drive.actionBuilder(currentPose), currentPose,
                HiveRoutePlanner.waypoints(teamColor, currentPose, stopPose, false), stopPose);
    }

    /**
     * 固定途径点版本：严格按调用方给定的途经点行驶，不做任何自动判定 / 重规划（全程样条）。
     * 供 AutoRoutine 使用（{@code AutoRoutine.RoutineRoutes} 生成的固定路线）。
     */
    public GoToStopPose(TeamColor teamColor, MecanumDrive drive, Pose2d stopPose,
                        List<Pose2d> viaWaypoints) {
        Pose2d currentPose = RobotPosition.getInstance().getPose2d();
        this.trajectoryAction = splineRoute(
                drive.actionBuilder(currentPose), currentPose, viaWaypoints, stopPose);
    }

    /**
     * 用样条把「起点 → 各途径点 → 停靠点」连成一条连续路径。
     *
     * <p>每段切线 = 上一点指向本点的方向角；与上一点重合的途径点自动跳过，
     * 避免零长度段导致样条退化。
     *
     * @return 轨迹 Action；若所有点都与起点重合（已在停靠点）则返回 {@code null}，
     *         因为零长度的 {@code strafeToLinearHeading} 会在库内 {@code diff / norm}
     *         处产生 NaN 切线并抛异常
     */
    private static Action splineRoute(TrajectoryActionBuilder builder, Pose2d start,
                                      List<Pose2d> viaWaypoints, Pose2d stopPose) {
        Pose2d prev = start;
        boolean hasSegment = false;
        if (viaWaypoints != null) {
            for (Pose2d wp : viaWaypoints) {
                if (samePosition(prev, wp)) {
                    continue;
                }
                builder = builder.splineToLinearHeading(wp, tangent(prev, wp));
                prev = wp;
                hasSegment = true;
            }
        }
        if (samePosition(prev, stopPose)) {
            return hasSegment ? builder.build() : null;
        }
        return builder.splineToLinearHeading(stopPose, tangent(prev, stopPose)).build();
    }

    /** 两点的位置是否重合（1e-6 in 容差）。 */
    private static boolean samePosition(Pose2d a, Pose2d b) {
        double dx = b.position.x - a.position.x;
        double dy = b.position.y - a.position.y;
        return dx * dx + dy * dy < 1e-12;
    }

    /** 上一点指向本点的方向角（弧度），用作该点的样条切线。 */
    private static double tangent(Pose2d from, Pose2d to) {
        return Math.atan2(to.position.y - from.position.y, to.position.x - from.position.x);
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        if (trajectoryAction == null) {
            packet.put("GoToStopPose", "Already at stop pose");
            return false;
        }
        packet.put("GoToStopPose", "Parking...");
        return trajectoryAction.run(packet);
    }
}
