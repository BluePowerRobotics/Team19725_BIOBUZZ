package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;

/**
 * 段间「停稳确认」动作：由 {@link PathEngine#WAIT_SEGMENT_SETTLED} 控制是否插入。
 *
 * <p>每帧从 {@link RobotPosition} 取实际位姿，用相邻帧差估算线速度 / 角速度，
 * 连续 {@link PathEngine#SETTLE_STILL_SEC} 秒低于阈值即视为本段已完成，返回 {@code false}
 * 让 Road Runner 进入下一段；超过 {@link PathEngine#SETTLE_TIMEOUT_SEC} 仍未停稳则放行，
 * 避免定位异常把整条路径卡死。
 *
 * <p>只读取定位、不下发任何功率，因此对底盘没有额外驱动作用。
 */
public final class SettleAction implements Action {

    private boolean initialized = false;
    private Pose2d lastPose;
    private long lastNanos;
    private double stillSec = 0.0;
    private double elapsedSec = 0.0;

    @Override
    public boolean run(TelemetryPacket packet) {
        Pose2d now = RobotPosition.getInstance().getPose2d();
        long nowNanos = System.nanoTime();

        if (!initialized) {
            initialized = true;
            lastPose = now;
            lastNanos = nowNanos;
            return true;
        }

        double dt = (nowNanos - lastNanos) / 1e9;
        if (dt <= 0) {
            return true;
        }
        elapsedSec += dt;

        double dx = now.position.x - lastPose.position.x;
        double dy = now.position.y - lastPose.position.y;
        double linearVel = Math.hypot(dx, dy) / dt;
        double dHeading = now.heading.toDouble() - lastPose.heading.toDouble();
        double angularVel = Math.abs(Math.atan2(Math.sin(dHeading), Math.cos(dHeading))) / dt;

        if (linearVel < PathEngine.SETTLE_MAX_LINEAR_VEL
                && angularVel < PathEngine.SETTLE_MAX_ANGULAR_VEL) {
            stillSec += dt;
        } else {
            stillSec = 0.0;
        }

        lastPose = now;
        lastNanos = nowNanos;

        packet.put("settle/linearVel(in/s)", linearVel);
        packet.put("settle/angularVel(rad/s)", angularVel);
        packet.put("settle/stillSec", stillSec);

        if (stillSec >= PathEngine.SETTLE_STILL_SEC) {
            return false;                        // 已停稳 → 本动作结束
        }
        return elapsedSec < PathEngine.SETTLE_TIMEOUT_SEC;   // 超时兜底放行
    }
}
