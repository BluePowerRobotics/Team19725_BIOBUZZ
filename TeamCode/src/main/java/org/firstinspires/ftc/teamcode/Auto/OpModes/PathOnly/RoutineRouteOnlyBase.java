package org.firstinspires.ftc.teamcode.Auto.OpModes.PathOnly;

import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.Auto.Action.Move.HiveSideSwap;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;

/**
 * <b>固定路线（Routine 系列）PathOnly</b> 基类：按比赛程序的分段顺序跑完整固定路线，不瞄准、不发射、不吃球。
 *
 * <h3>段序（与 {@code RoutineBase} 一致）</h3>
 * <pre>
 *   起点 → 第二发射点 → [HIVE 非抬升侧 ? 第一发射点 → 回第二发射点] → 续走段
 *   → 剩余时间到阈值 → 自适应停靠
 * </pre>
 * 其中「HIVE 是否抬升侧」用 {@link HiveSideSwap#isHiveLifted()} 判定，与比赛程序同源。
 *
 * <p>子类只给出 5 个路线键（主路线族与推球族各一套）。
 */
public abstract class RoutineRouteOnlyBase extends FixedRouteOnlyBase {

    /** 起点 → 第二发射点。 */
    protected abstract RouteKey toSecondShootKey();

    /** 第二发射点 → 第一发射点。 */
    protected abstract RouteKey toFirstShootKey();

    /** 第一发射点 → 第二发射点。 */
    protected abstract RouteKey backToSecondKey();

    /** 续走段。 */
    protected abstract RouteKey continueKey();

    /** 停靠段（自适应）。 */
    protected abstract RouteKey parkingKey();

    private int stage;

    @Override
    protected Action buildParkPath() {
        return route(parkingKey());
    }

    @Override
    protected Action nextPreParkAction() {
        while (true) {
            switch (stage) {
                case 0:
                    stage = 1;
                    return route(toSecondShootKey());
                case 1:
                    // 抬升侧：直接续走；非抬升侧：先往返第一发射点
                    stage = HiveSideSwap.isHiveLifted() ? 4 : 2;
                    break;
                case 2:
                    stage = 3;
                    return route(toFirstShootKey());
                case 3:
                    stage = 4;
                    return route(backToSecondKey());
                case 4:
                    stage = 5;
                    return route(continueKey());
                default:
                    return null;
            }
        }
    }
}
