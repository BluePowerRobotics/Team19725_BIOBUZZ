package org.firstinspires.ftc.teamcode.Auto.ActionCall;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.Action.Score.FixedShootAction;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.List;

/**
 * 自动阶段的<b>运行上下文</b>：把「一块 OpMode 里现成的硬件与当前决策参数」打包传给
 * {@link AutoActionDispatcher}，使动作构建不再依赖 OpMode 的成员变量。
 *
 * <p>不可变对象，由 {@link Builder} 一次装配；同一场程序里硬件部分不变，
 * 决策参数（目标区号、趟次、停靠路线）在状态切换时用 {@link #toBuilder()} 派生新实例。
 *
 * <p><b>允许为 null 的字段</b>：不参与本板块的硬件（例如 ParkOnly 程序没有
 * {@code turret}、测试程序没有 {@code sweeper}）。只在该步骤确实需要时才设置，
 * 由各板块步骤表按需取用。
 */
public final class AutoContext {

    private final TeamColor team;
    private final MecanumDrive drive;
    private final Sweeper sweeper;
    private final Turret turretBig;
    private final Turret turretSmall;
    private final Pose2d goal;
    private final Pose2d stopPose;
    private final List<Pose2d> stopVia;
    private final org.firstinspires.ftc.teamcode.Auto.Route.RouteKey routeKey;
    private final List<org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction.Segment> splineSegments;
    private final Pose2d targetPose;
    private final FixedShootAction.JsonPoint shootPoint;
    private final int shots;
    private final int areaIndex;
    private final int eatPointIndex;
    private final boolean throughHive;
    private final boolean manualFeed;
    private final boolean allyZoneGuard;
    private final ElapsedTime matchTime;
    private final long parkDurationMs;
    private final long parkLeadMs;
    private final RouteKey parkRouteKey;

    private AutoContext(Builder b) {
        this.team = b.team;
        this.drive = b.drive;
        this.sweeper = b.sweeper;
        this.turretBig = b.turretBig;
        this.turretSmall = b.turretSmall;
        this.goal = b.goal;
        this.stopPose = b.stopPose;
        this.stopVia = b.stopVia;
        this.routeKey = b.routeKey;
        this.splineSegments = b.splineSegments;
        this.targetPose = b.targetPose;
        this.shootPoint = b.shootPoint;
        this.shots = b.shots;
        this.areaIndex = b.areaIndex;
        this.eatPointIndex = b.eatPointIndex;
        this.throughHive = b.throughHive;
        this.manualFeed = b.manualFeed;
        this.allyZoneGuard = b.allyZoneGuard;
        this.matchTime = b.matchTime;
        this.parkDurationMs = b.parkDurationMs;
        this.parkLeadMs = b.parkLeadMs;
        this.parkRouteKey = b.parkRouteKey;
    }

    /** 装配新上下文；{@code team} 与 {@code drive} 必填。 */
    public static Builder builder(TeamColor team, MecanumDrive drive) {
        return new Builder(team, drive);
    }

    /** 基于当前上下文派生（改一两个字段时用）。 */
    public Builder toBuilder() {
        Builder b = new Builder(team, drive);
        b.sweeper = sweeper;
        b.turretBig = turretBig;
        b.turretSmall = turretSmall;
        b.goal = goal;
        b.stopPose = stopPose;
        b.stopVia = stopVia;
        b.routeKey = routeKey;
        b.splineSegments = splineSegments;
        b.targetPose = targetPose;
        b.shootPoint = shootPoint;
        b.shots = shots;
        b.areaIndex = areaIndex;
        b.eatPointIndex = eatPointIndex;
        b.throughHive = throughHive;
        b.manualFeed = manualFeed;
        b.allyZoneGuard = allyZoneGuard;
        b.matchTime = matchTime;
        b.parkDurationMs = parkDurationMs;
        b.parkLeadMs = parkLeadMs;
        b.parkRouteKey = parkRouteKey;
        return b;
    }

    public TeamColor team() {
        return team;
    }

    public MecanumDrive drive() {
        return drive;
    }

    public Sweeper sweeper() {
        return sweeper;
    }

    public Turret turretBig() {
        return turretBig;
    }

    public Turret turretSmall() {
        return turretSmall;
    }

    /** 瞄准目标（发射点在世界坐标下的落点）。 */
    public Pose2d goal() {
        return goal;
    }

    /** 停靠点位姿。 */
    public Pose2d stopPose() {
        return stopPose;
    }

    /** 前往停靠点的固定途经点（外车道）；为 null 表示不指定途经点。 */
    public List<Pose2d> stopVia() {
        return stopVia;
    }

    /** 样线路径的途经段（{@code SplineMoveAction.Segment}）；为 null 表示不使用样线移动。 */
    public List<org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction.Segment> splineSegments() {
        return splineSegments;
    }

    /** {@link AutoStep#GUARDED_ROUTE} 要跑的固定路线（{@link org.firstinspires.ftc.teamcode.Auto.Route.RouteKey}）。 */
    public org.firstinspires.ftc.teamcode.Auto.Route.RouteKey routeKey() {
        return routeKey;
    }

    /** {@link AutoStep#MOVE_TO_POSE} / {@link AutoStep#SWEEP} 的目标位姿。 */
    public Pose2d targetPose() {
        return targetPose;
    }

    /** 固定点发射的靶点；为 null 时走各 Action 的默认点。 */
    public FixedShootAction.JsonPoint shootPoint() {
        return shootPoint;
    }

    /** 本次发射发数。 */
    public int shots() {
        return shots;
    }

    /** 目标发射区序号（0 起）。 */
    public int areaIndex() {
        return areaIndex;
    }

    /** 目标取球点序号（0 起）。 */
    public int eatPointIndex() {
        return eatPointIndex;
    }

    /** 前往发射区时是否经 Hive 下方。 */
    public boolean throughHive() {
        return throughHive;
    }

    /** 发射是否使用手动递球机制（{@code ManualFeedShootAction}）。 */
    public boolean manualFeed() {
        return manualFeed;
    }

    /** 是否启用盟友禁区守卫。 */
    public boolean allyZoneGuard() {
        return allyZoneGuard;
    }

    /** 比赛计时器（从自动阶段开始计时）。 */
    public ElapsedTime matchTime() {
        return matchTime;
    }

    /** {@link AutoStep#PARK} 的停靠持续时长。 */
    public long parkDurationMs() {
        return parkDurationMs;
    }

    /** {@link AutoStep#PARK} 的提前量（距结束多少毫秒开始进位）。 */
    public long parkLeadMs() {
        return parkLeadMs;
    }

    /** {@link AutoStep#WAIT_PARK_WINDOW} 使用的进位路线。 */
    public RouteKey parkRouteKey() {
        return parkRouteKey;
    }

    /** 上下文装配器。 */
    public static final class Builder {

        private final TeamColor team;
        private final MecanumDrive drive;
        private Sweeper sweeper;
        private Turret turretBig;
        private Turret turretSmall;
        private Pose2d goal;
        private Pose2d stopPose;
        private List<Pose2d> stopVia;
        private org.firstinspires.ftc.teamcode.Auto.Route.RouteKey routeKey;
        private List<org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction.Segment> splineSegments;
        private Pose2d targetPose;
        private FixedShootAction.JsonPoint shootPoint;
        private int shots = 4;
        private int areaIndex;
        private int eatPointIndex;
        private boolean throughHive;
        private boolean manualFeed;
        private boolean allyZoneGuard;
        private ElapsedTime matchTime;
        private long parkDurationMs = 4000;
        private long parkLeadMs = 4000;
        private RouteKey parkRouteKey;

        private Builder(TeamColor team, MecanumDrive drive) {
            this.team = team;
            this.drive = drive;
        }

        public Builder sweeper(Sweeper sweeper) {
            this.sweeper = sweeper;
            return this;
        }

        public Builder turrets(Turret turretBig, Turret turretSmall) {
            this.turretBig = turretBig;
            this.turretSmall = turretSmall;
            return this;
        }

        public Builder goal(Pose2d goal) {
            this.goal = goal;
            return this;
        }

        public Builder stopPose(Pose2d stopPose) {
            this.stopPose = stopPose;
            return this;
        }

        public Builder stopVia(List<Pose2d> stopVia) {
            this.stopVia = stopVia;
            return this;
        }

        public Builder routeKey(org.firstinspires.ftc.teamcode.Auto.Route.RouteKey routeKey) {
            this.routeKey = routeKey;
            return this;
        }

        public Builder splineSegments(List<org.firstinspires.ftc.teamcode.Auto.Action.Move.SplineMoveAction.Segment> splineSegments) {
            this.splineSegments = splineSegments;
            return this;
        }

        public Builder targetPose(Pose2d targetPose) {
            this.targetPose = targetPose;
            return this;
        }

        public Builder shootPoint(FixedShootAction.JsonPoint shootPoint) {
            this.shootPoint = shootPoint;
            return this;
        }

        public Builder shots(int shots) {
            this.shots = shots;
            return this;
        }

        public Builder areaIndex(int areaIndex) {
            this.areaIndex = areaIndex;
            return this;
        }

        public Builder eatPointIndex(int eatPointIndex) {
            this.eatPointIndex = eatPointIndex;
            return this;
        }

        public Builder throughHive(boolean throughHive) {
            this.throughHive = throughHive;
            return this;
        }

        public Builder manualFeed(boolean manualFeed) {
            this.manualFeed = manualFeed;
            return this;
        }

        public Builder allyZoneGuard(boolean allyZoneGuard) {
            this.allyZoneGuard = allyZoneGuard;
            return this;
        }

        public Builder matchTime(ElapsedTime matchTime) {
            this.matchTime = matchTime;
            return this;
        }

        public Builder parkDurationMs(long parkDurationMs) {
            this.parkDurationMs = parkDurationMs;
            return this;
        }

        public Builder parkLeadMs(long parkLeadMs) {
            this.parkLeadMs = parkLeadMs;
            return this;
        }

        public Builder parkRouteKey(RouteKey parkRouteKey) {
            this.parkRouteKey = parkRouteKey;
            return this;
        }

        public AutoContext build() {
            return new AutoContext(this);
        }
    }
}
