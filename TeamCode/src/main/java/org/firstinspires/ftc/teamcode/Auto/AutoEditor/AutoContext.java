package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;

/**
 * 执行上下文：由 OpMode 注入，{@link AutoActionRegistry} 的每个 factory 都从这里取硬件。
 *
 * <p>设计理由（README §3.1）：{@code ActionSpec.factory} 是
 * {@code Function<ParsedParams, Action>} 而不是反射构造，因为绝大多数 action 的构造函数依赖
 * {@code RobotPosition.getInstance()} / {@code Sweeper} / {@code Turret} 这些单例或已构造的控制器。
 * 把它们统一收进本类，factory 只写 {@code ctx.sweeper()} 即可。</p>
 *
 * <p>本类允许持有 Controllers（它在 {@code Auto/AutoEditor/} 下，不受
 * "utility/ 不得依赖 Controllers" 的红线约束）。</p>
 */
public final class AutoContext {

    private HardwareMap hardwareMap;
    private TeamColor teamColor;
    private Sweeper sweeper;
    private Turret turret;
    private ActionRunner actionRunner;
    private Telemetry telemetry;
    private Chassis chassis;
    private ElapsedTime matchTime;
    private long durationMs;
    private AutoProgram program;
    private int nodeIndex;

    public AutoContext() {
        this.teamColor = TeamColor.RED;
        this.durationMs = 30000L;
    }

    // ==================== 基本字段 ====================

    public HardwareMap hardwareMap() {
        return hardwareMap;
    }

    public AutoContext hardwareMap(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        return this;
    }

    public TeamColor teamColor() {
        return teamColor == null ? TeamColor.RED : teamColor;
    }

    public AutoContext teamColor(TeamColor teamColor) {
        this.teamColor = teamColor;
        return this;
    }

    /** 队色名字符串 {@code "RED"} / {@code "BLUE"}。 */
    public String teamColorName() {
        return teamColor() == TeamColor.BLUE ? "BLUE" : "RED";
    }

    public Sweeper sweeper() {
        return sweeper;
    }

    public AutoContext sweeper(Sweeper sweeper) {
        this.sweeper = sweeper;
        return this;
    }

    public Turret turret() {
        return turret;
    }

    public AutoContext turret(Turret turret) {
        this.turret = turret;
        return this;
    }

    public ActionRunner actionRunner() {
        return actionRunner;
    }

    public AutoContext actionRunner(ActionRunner actionRunner) {
        this.actionRunner = actionRunner;
        return this;
    }

    public Telemetry telemetry() {
        return telemetry;
    }

    public AutoContext telemetry(Telemetry telemetry) {
        this.telemetry = telemetry;
        return this;
    }

    public Chassis chassis() {
        return chassis;
    }

    public AutoContext chassis(Chassis chassis) {
        this.chassis = chassis;
        return this;
    }

    /**
     * 比赛计时器。{@code ParkInZoneAction} 需要它来计算剩余时间；
     * 没注入时返回一个"永远从 0 开始"的兜底实例，保证 factory 不 NPE。
     */
    public ElapsedTime matchTime() {
        if (matchTime == null) {
            matchTime = new ElapsedTime();
        }
        return matchTime;
    }

    public AutoContext matchTime(ElapsedTime matchTime) {
        this.matchTime = matchTime;
        return this;
    }

    public long durationMs() {
        return durationMs;
    }

    public AutoContext durationMs(long durationMs) {
        this.durationMs = durationMs > 0 ? durationMs : 30000L;
        return this;
    }

    public AutoProgram program() {
        return program;
    }

    public AutoContext program(AutoProgram program) {
        this.program = program;
        return this;
    }

    /** 当前正在执行的节点下标（-1 = 无）。 */
    public int nodeIndex() {
        return nodeIndex;
    }

    public void nodeIndex(int nodeIndex) {
        this.nodeIndex = nodeIndex;
    }

    // ==================== 派生取值 ====================

    /** 当前位姿。{@code RobotPosition} 未初始化时返回原点，绝不抛异常。 */
    public Pose2d pose() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null) {
            return new Pose2d(0.0d, 0.0d, 0.0d);
        }
        return robotPosition.getPose2d();
    }

    /** 发射目标点。未初始化时返回原点。 */
    public Pose2d goalPose() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null) {
            return new Pose2d(0.0d, 0.0d, 0.0d);
        }
        return robotPosition.getGoalPose();
    }

    /** 底盘。{@code RobotPosition} 未初始化时返回 {@code null}（调用方需判空）。 */
    public MecanumDrive drive() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null) {
            return null;
        }
        return robotPosition.getDrive();
    }

    /** 球数。未初始化时返回 0。 */
    public int ballCount() {
        RobotPosition robotPosition = RobotPosition.getInstanceOrNull();
        if (robotPosition == null) {
            return 0;
        }
        return robotPosition.getBallCount();
    }

    /** 是否已初始化好全部依赖。 */
    public boolean isReady() {
        return sweeper != null && turret != null && actionRunner != null;
    }

    @Override
    public String toString() {
        return "AutoContext{" + teamColorName() + ", sweeper=" + (sweeper != null)
                + ", turret=" + (turret != null) + ", runner=" + (actionRunner != null) + "}";
    }
}
