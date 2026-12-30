package org.firstinspires.ftc.teamcode.Auto.ActionCall;

import com.acmerobotics.roadrunner.Action;

import org.firstinspires.ftc.teamcode.Auto.ActionCall.Conservative.AutoConservativeCalls;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.FullFeatured.AutoFullFeaturedCalls;
import org.firstinspires.ftc.teamcode.Auto.ActionCall.Routine.AutoRoutineCalls;
import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;

/**
 * 自动阶段<b>Action 调用层的总调用程序</b>：全仓唯一的「步骤 / 路线」入口。
 *
 * <h3>为什么需要它</h3>
 * <p>同一个步骤在不同板块下的实现不同（例如 {@link AutoStep#GO_TO_SHOOT_AREA} 在完整族走
 * 三等分点 Hive 检查、在保守族走单段直达）；同一个程序家族的路线选择也必须集中。
 * OpMode 只表达「我现在要做哪一步」，由本类决定「用哪个 Action、哪条路线」。
 *
 * <h3>调用契约</h3>
 * <ul>
 *   <li>不顺手的步骤会抛 {@link UnsupportedOperationException}，<b>绝不返回 null</b>——
 *       宁可在测试台上立刻炸掉，也不要静默跳过导致场上少打一球；</li>
 *   <li>路线与板块无关：{@link #route} 只按 {@link RouteKey} 与队伍颜色取几何，
 *       保留 {@code board} 参数是为了让 OpMode 的调用形式对称、便于将来按板块分叉；</li>
 *   <li>本类不做硬件操作，只做对象构建；真正执行由 {@code ActionRunner} 驱动。</li>
 * </ul>
 */
public final class AutoActionDispatcher {

    private AutoActionDispatcher() {
    }

    /**
     * 按板块把步骤解析成可入队 Action。
     *
     * @param board 能力板块，决定用哪张步骤表
     * @param step  步骤标识
     * @param ctx   运行上下文（硬件 + 本次决策参数）
     */
    public static Action action(AutoBoard board, AutoStep step, AutoContext ctx) {
        switch (board) {
            case FULL_FEATURED:
                return AutoFullFeaturedCalls.build(step, ctx);
            case CONSERVATIVE:
                return AutoConservativeCalls.build(step, ctx);
            case ROUTINE:
                return AutoRoutineCalls.build(step, ctx);
            default:
                throw new IllegalArgumentException("未登记的自动板块 " + board);
        }
    }

    /**
     * 取一段路线 Action。
     *
     * @param board 板块（当前不影响路线取值，保留以便将来按板块分叉）
     * @param key   路线标识
     * @param ctx   运行上下文，只用其中的队伍颜色
     */
    public static Action route(AutoBoard board, RouteKey key, AutoContext ctx) {
        return AutoRoutes.route(key, ctx.team());
    }
}
