package org.firstinspires.ftc.teamcode.Auto.Action.Avoid;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.function.LongSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.ConservativeGoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.RoutineMoveAction;
import org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction;

/**
 * 禁区<b>暂停</b>守卫：包在「底盘路线 Action」外层，闯入盟友活动区（我方禁止活动区）时
 * <b>原地停车等待</b>，禁区解除后<b>从当前位姿重建同一路线的剩余部分</b>继续跑。
 *
 * <p>与旧版「脱困」逻辑（{@code actionRunner.clear() + ConservativeGoToStopPose}）的区别：
 * <ul>
 *   <li>不清空动作队列、不改道去停靠点，因此不会打乱段序与状态机；</li>
 *   <li>暂停期间每帧把底盘速度归零，其它子系统（炮台 / 集球器）不受影响；</li>
 *   <li>禁区解除后用 {@link #resumeBuilder} 重建路线：各 {@code *PathJsonData} 的 build 方法与
 *       {@code RoutineMoveAction} / {@code SplineMoveAction} 都是「从当前位姿构建」，
 *       因此天然支持中途续跑，不会回到旧轨迹的错误起点。</li>
 * </ul>
 *
 * <p><b>判定</b>：每帧取 {@link RobotPosition#getPose2d()}，逐个比较
 * {@link AutoParams#activeZones(TeamColor, long)} 里<b>本时刻生效</b>的禁区，
 * 只要「底盘中心到任一禁区的距离 ≤ {@link #HoldClearanceIn}」就进入 holding
 * （{@link AutoParams.AllyZone#distanceTo(double, double)} 已给出点到多边形边界的距离，
 * 区域内部为 0，因此「已在禁区里」也一定会触发暂停）。
 *
 * <p><b>开关</b>：守卫由<b>各程序自己的开关</b>决定 —— 构造时传入 {@code guardEnabled}
 * （各 OpMode 把自己类里的 {@code ENABLE_ALLY_ZONE_GUARD} 传进来），再与禁区总开关
 * {@link AutoParams#useAllyZones} 取与：两者同时为 true 才真正启用暂停守卫。
 * 因此每个程序都能单独开启 / 关闭本程序的禁区守卫，互不影响。
 */
public class AllyZoneHoldAction implements Action {

    /**
     * 触发暂停的安全距离（英寸，Dashboard 可调）：
     * 底盘中心到任一生效禁区的距离 ≤ 本值即停车等待。
     */
    public static double HoldClearanceIn = 5.0;

    /** 本实例是否启用暂停守卫（由各程序自己的 {@code ENABLE_ALLY_ZONE_GUARD} 传入）。 */
    private final boolean guardEnabled;

    /** 未显式传入计时器时使用的全场时间源（默认恒 0 ms，即只按 0 ms 时刻的生效窗口判定）。 */
    private static final LongSupplier DEFAULT_MATCH_MS = () -> 0L;

    private final TeamColor teamColor;
    private final MecanumDrive drive;
    /** 路线重建器：禁区解除时调用，返回「同一路线、从当前位姿重新构建」的 Action */
    private final Supplier<Action> resumeBuilder;
    /** 当前自动阶段已流逝时间（ms）的来源 */
    private final LongSupplier matchMs;

    /** 当前正在推进的路线 Action（首次即构造时传入的 inner） */
    private Action current;
    /** 是否处于暂停等待中 */
    private boolean holding;

    /**
     * @param team           队伍颜色（决定查红方还是蓝方的禁区表）
     * @param drive          底盘（暂停时用于下发 0 速度）
     * @param inner          被包裹的底盘路线 Action
     * @param resumeBuilder  禁区解除后重建同一路线的工厂（通常写成 {@code () -> 原表达式}）
     */
    public AllyZoneHoldAction(TeamColor team, MecanumDrive drive, Action inner,
                              Supplier<Action> resumeBuilder) {
        this(team, drive, inner, resumeBuilder, DEFAULT_MATCH_MS, true);
    }

    /**
     * 带计时器的版本：用 OpMode 里 {@code ElapsedTime matchTime} 取当前 match 时间，
     * 从而正确匹配 {@link AutoParams.AllyZone#activeAt(long)} 的时间窗。
     */
    public AllyZoneHoldAction(TeamColor team, MecanumDrive drive, Action inner,
                              Supplier<Action> resumeBuilder, ElapsedTime matchTime) {
        this(team, drive, inner, resumeBuilder,
                matchTime == null ? DEFAULT_MATCH_MS : () -> (long) matchTime.milliseconds(), true);
    }

    /**
     * 带<b>本程序专属守卫开关</b>的版本：各 OpMode 传入自己的
     * {@code ENABLE_ALLY_ZONE_GUARD}，即可在程序内单独开启 / 关闭禁区守卫。
     */
    public AllyZoneHoldAction(TeamColor team, MecanumDrive drive, Action inner,
                              Supplier<Action> resumeBuilder, ElapsedTime matchTime,
                              boolean guardEnabled) {
        this(team, drive, inner, resumeBuilder,
                matchTime == null ? DEFAULT_MATCH_MS : () -> (long) matchTime.milliseconds(), guardEnabled);
    }

    private AllyZoneHoldAction(TeamColor team, MecanumDrive drive, Action inner,
                               Supplier<Action> resumeBuilder, LongSupplier matchMs, boolean guardEnabled) {
        this.teamColor = team;
        this.drive = drive;
        this.current = inner;
        this.resumeBuilder = resumeBuilder;
        this.matchMs = (matchMs == null) ? DEFAULT_MATCH_MS : matchMs;
        this.guardEnabled = guardEnabled;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        // 守卫关闭：等价于没有包裹，直接透传
        if (!isGuardActive()) {
            holding = false;
            return current.run(packet);
        }

        Pose2d pose = RobotPosition.getInstance().getPose2d();
        if (pose != null && insideHoldRange(pose)) {
            // 进入 / 保持暂停：底盘速度归零，inner 不推进
            holding = true;
            stopChassis(packet, pose);
            return true;
        }

        if (holding) {
            // 禁区解除：从当前位姿重建同一路线的剩余部分后继续
            holding = false;
            Action resumed = (resumeBuilder == null) ? null : resumeBuilder.get();
            if (resumed != null) {
                current = resumed;
            }
            packet.put("AllyZoneHold", "resumed");
        }
        return current.run(packet);
    }

    /** 暂停：底盘速度归零，并把等待状态写进遥测。 */
    private void stopChassis(@NonNull TelemetryPacket packet, Pose2d pose) {
        if (drive != null) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
        packet.put("AllyZoneHold", "holding");
        packet.put("AllyZoneHold x", pose.position.x);
        packet.put("AllyZoneHold y", pose.position.y);
    }

    /** 底盘中心是否已进入「任一生效禁区 + {@link #HoldClearanceIn}」范围。 */
    private boolean insideHoldRange(Pose2d pose) {
        long ms = matchMs.getAsLong();
        for (AutoParams.AllyZone zone : AutoParams.activeZones(teamColor, ms)) {
            if (zone.distanceTo(pose.position.x, pose.position.y) <= HoldClearanceIn) {
                return true;
            }
        }
        return false;
    }

    /** 守卫是否生效（本程序专属开关 + 禁区总开关）。 */
    private boolean isGuardActive() {
        return guardEnabled && AutoParams.useAllyZones;
    }
}
