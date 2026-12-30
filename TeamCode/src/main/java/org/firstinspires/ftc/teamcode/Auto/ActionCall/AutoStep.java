package org.firstinspires.ftc.teamcode.Auto.ActionCall;

/**
 * 自动阶段<b>步骤</b>标识：OpMode 只按「步骤」要动作，不认具体实现类。
 *
 * <p>每个枚举值对应 {@code Action/} 下的一个或一组动作；同一枚举在不同 {@link AutoBoard}
 * 下可能解析到不同实现（例如保守族用单段行驶版、完整族用三等分点检查版），
 * 这正是 {@link AutoActionDispatcher} 存在的意义。
 *
 * <p>路线<b>不</b>在这里表达——路线一律走 {@code AutoRoutes.route(RouteKey, team)}，
 * 由 {@link AutoActionDispatcher#route} 收口。
 */
public enum AutoStep {

    /** 开局发射（停在起点不动，按固定/自动瞄准打完开局球数）。 */
    OPENING_SHOOT,

    /** HIVE 下方固定点发射（备用路线终点，航向已转 180°）。 */
    HIVE_DOWN_SHOOT,

    /** 循环中的瞄准发射（一次扳机/单发，按 {@code shots} 发数）。 */
    AIM_SHOOT,

    /** 炮台转向 + 底盘不动发射（{@code AutoTurretAimShootWithChassisAction}）。 */
    CHASSIS_AIM_SHOOT,

    /** 前往发射区（完整族走三等分点 Hive 检查，保守/固定路线族走单段直达）。 */
    GO_TO_SHOOT_AREA,

    /** 经 Hive 下方前往最近的发射区。 */
    GO_TO_SHOOT_AREA_VIA_HIVE,

    /** 绕开 Hive 前往最近的发射区。 */
    GO_TO_SHOOT_AREA_AVOID_HIVE,

    /** 经 Hive 下方前往另一个发射区。 */
    GO_TO_OTHER_AREA_VIA_HIVE,

    /** 绕开 Hive 前往另一个发射区。 */
    GO_TO_OTHER_AREA_AVOID_HIVE,

    /** 前往最近的取球点。 */
    GO_TO_NEAREST_EAT_POINT,

    /** 前往指定序号的取球点。 */
    GO_TO_EAT_POINT,

    /** 就地吃球（底盘不动）。 */
    EAT,

    /** 一个循环结束（完整族的整趟路线 + 吃球）。 */
    CYCLE_END,

    /** 前往停车点（含 Hive 检查 / 固定途经点两种策略）。 */
    GO_TO_STOP_POSE,

    /** 在停靠格内停车（按剩余时间等待后进位）。 */
    PARK,

    /**
     * 停靠窗口：把「进位路线」包在盟友禁区守卫里，冲突时原地等待、解除后自动续跑。
     * 需要 {@link AutoContext#parkRouteKey()}。
     */
    WAIT_PARK_WINDOW,

    /** 移动到指定位姿（{@code RoutineMoveAction}）。 */
    MOVE_TO_POSE,

    /** 中段单发发射（非开局爆发模式）。 */
    SHOOT_SINGLE,

    /**
     * 中段单发发射（底盘主动转向球门版）。
     * 仅 FullFeatured 板块提供。
     */
    CHASSIS_AIM_SINGLE,

    /**
     * 前往<b>未访问过</b>的最近取球点，并绕开 Hive。
     * 仅 FullFeatured 板块提供（依赖取球点访问记账）。
     */
    GO_TO_UNVISITED_EAT_POINT_AVOID_HIVE,

    /**
     * 前往<b>未访问过</b>的最近取球点，从 Hive 底部穿过。
     * 仅 FullFeatured 板块提供。
     */
    GO_TO_UNVISITED_EAT_POINT_VIA_HIVE,

    /** 扫球移动（{@code SweepMoveAction}，边扫边走到指定位姿）。 */
    SWEEP,

    /**
     * 连续路线（{@code ContinuousRouteAction}：单条轨迹完成取球 + 吃球 + 移动 + 瞄准发射）。
     * 仅 FullFeatured 板块提供。
     */
    CONTINUOUS_ROUTE,

    /**
     * 循环路线（{@code AutoCycleAction}：与 {@link #CONTINUOUS_ROUTE} 同形态，内部策略不同）。
     * 仅 FullFeatured 板块提供。
     */
    CYCLE_ROUTE,

    /** 样线移动并带盟友禁区守卫（移动时带吸球器）。 */
    GUARDED_SPLINE_MOVE,

    /** 样线移动并带盟友禁区守卫（移动时<b>不带</b>吸球器）。 */
    GUARDED_SPLINE_MOVE_NO_SWEEP,

    /**
     * 跑一段<b>固定路线</b>并带盟友禁区守卫。
     * 需要 {@link AutoContext#routeKey()}。
     */
    GUARDED_ROUTE,

    /**
     * 经 Hive 底部前往指定发射区并带盟友禁区守卫。
     * 需要 {@link AutoContext#areaIndex()} 与 {@link AutoContext#goal()}。
     */
    GUARDED_GO_TO_SHOOT_AREA_VIA_HIVE,

    /**
     * 「推球两段 + 并行抬铲」组合：先跑 {@code ROUTINE_PUSH_SEG_ONLY}（不放铲、不开吸球、段末速度 0），
     * 再并行跑 {@code ROUTINE_PUSH_AFTER} 与「延时 1 s 抬铲」。
     */
    PUSH_TO_SECOND_SHOOT_SEQUENCE,

    /** 移动到指定位姿并带盟友禁区守卫（{@code AllyZoneHoldAction} 包裹），移动时带吸球器。 */
    GUARDED_MOVE_TO_POSE,

    /** 移动到指定位姿并带盟友禁区守卫，移动时<b>不带</b>吸球器（铲子已抬/不吸球）。 */
    GUARDED_MOVE_TO_POSE_NO_SWEEP,

    /** 扫球移动到指定位姿并带盟友禁区守卫。 */
    GUARDED_SWEEP,

    /** 移动到发射位姿并带盟友禁区守卫 + 提前预载炮台（{@code ApproachPreloadAction}）。 */
    PRELOAD_GUARDED_MOVE_TO_POSE
}
