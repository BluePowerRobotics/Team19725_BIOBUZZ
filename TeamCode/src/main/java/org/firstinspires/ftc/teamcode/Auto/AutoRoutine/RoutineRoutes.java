package org.firstinspires.ftc.teamcode.Auto.AutoRoutine;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * AutoRoutine 专用<b>固定途径点路线表</b>。
 *
 * <p>与 {@link HiveRoutePlanner} 的区别：这里的途径点<b>完全由固定几何常数生成</b>，
 * 不做任何运行时判定——不判断直线是否可行、不选最短侧、不做被阻挡重规划、不加圆弧。
 * 每次移动都使用同一组固定途径点，行为可预测、可逐段调参。
 *
 * <p>绕行路线（{@link #outerLaneVia}）为「外车道 L 形」：
 * <pre>
 *   起点 → (approachX(起点侧), outerY) → [(approachX(终点侧), outerY)] → (approachX(终点侧), 终点y) → 终点
 * </pre>
 * 其中 {@code approachX ≈ ±38.55}、{@code outerY ≈ ±39.55}，均满足
 * 「Hive 矩形外扩 对角半长 + 安全间隙」的约束，因此全程不进入禁区、不触碰 Hive 禁线。
 *
 * <p>穿 Hive 路线（{@link #underHiveVia}）为「Hive 正下方走廊」：
 * <pre>
 *   起点 → (approachX(起点侧), traverseY) → (0, traverseY) → (approachX(终点侧), traverseY)
 *        → (approachX(终点侧), 终点y) → 终点
 * </pre>
 * {@code traverseY ≈ ±12.5} 位于禁线与矩形内侧边界之间。
 *
 * <p>{@link #directVia()} 表示<b>明确直连、不设任何途经点</b>。
 */
@Config
public final class RoutineRoutes {

    /** Hive 矩形在 x 方向的半宽（Dashboard 可改） */
    public static double hiveHalfWidthX = 24.0;
    /** Hive 矩形靠场外一侧边界的 |y|（Dashboard 可改） */
    public static double hiveOuterAbsY = 25.0;
    /** Hive 正下方走廊的 |y|：禁线 |y|=24 与矩形内侧 |y|=1 的中点（Dashboard 可改） */
    public static double traverseAbsY = 12.5;
    /** 车道额外安全余量（英寸），在「对角半长 + hiveAvoidClearanceIn」之上再外扩（Dashboard 可改） */
    public static double laneExtraMarginIn = 0.0;

    /** 纵向外侧车道 |x| = 矩形半宽 + 对角半长 + 安全间隙 + 额外余量 */
    private static double approachAbsX() {
        return hiveHalfWidthX
                + HiveRoutePlanner.footprintDiagonalHalf() + HypParams.hiveAvoidClearanceIn
                + laneExtraMarginIn;
    }

    /** 横向外侧车道 |y| = 矩形外边界 + 对角半长 + 安全间隙 + 额外余量 */
    private static double outerLaneAbsY() {
        return hiveOuterAbsY
                + HiveRoutePlanner.footprintDiagonalHalf() + HypParams.hiveAvoidClearanceIn
                + laneExtraMarginIn;
    }

    private RoutineRoutes() {
    }

    /**
     * 固定外车道绕行途径点（不含起点与终点，末项为「终点 x 侧的纵向车道 + 终点 y」）。
     *
     * @param team 队伍颜色（决定车道在 ±y 哪一侧）
     * @param from 本段起点（只用其 x 符号决定起始侧，不参与避让判定）
     * @param to   本段终点
     */
    public static List<Pose2d> outerLaneVia(TeamColor team, Pose2d from, Pose2d to) {
        double outerY = HiveRoutePlanner.ySign(team) * outerLaneAbsY();
        int fromSide = from.position.x >= 0 ? 1 : -1;
        int toSide = to.position.x >= 0 ? 1 : -1;

        List<Pose2d> via = new ArrayList<>();
        via.add(new Pose2d(approachAbsX() * fromSide, outerY, HiveRoutePlanner.TRANSIT_HEADING));
        if (toSide != fromSide) {
            via.add(new Pose2d(approachAbsX() * toSide, outerY, HiveRoutePlanner.TRANSIT_HEADING));
        }
        via.add(new Pose2d(approachAbsX() * toSide, to.position.y, to.heading.toDouble()));
        return via;
    }

    /**
     * 固定「穿 Hive 正下方」途径点（不含起点与终点）。
     *
     * @param team 队伍颜色（决定走廊在 ±y 哪一侧）
     * @param from 本段起点（只用其 x 符号决定起始侧）
     * @param to   本段终点
     */
    public static List<Pose2d> underHiveVia(TeamColor team, Pose2d from, Pose2d to) {
        double hy = HiveRoutePlanner.ySign(team) * traverseAbsY;
        int fromSide = from.position.x >= 0 ? 1 : -1;
        int toSide = to.position.x >= 0 ? 1 : -1;

        List<Pose2d> via = new ArrayList<>();
        via.add(new Pose2d(approachAbsX() * fromSide, hy, HiveRoutePlanner.TRANSIT_HEADING));
        via.add(new Pose2d(0.0, hy, HiveRoutePlanner.TRANSIT_HEADING));
        via.add(new Pose2d(approachAbsX() * toSide, hy, HiveRoutePlanner.TRANSIT_HEADING));
        via.add(new Pose2d(approachAbsX() * toSide, to.position.y, to.heading.toDouble()));
        return via;
    }

    /** 明确直连：不设任何途经点（用于沿边界的直线扫球等固定动作）。 */
    public static List<Pose2d> directVia() {
        return Collections.emptyList();
    }
}
