package org.firstinspires.ftc.teamcode.Auto.Route.HiveDown;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.HiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/HiveDown} 组的<b>统一调用程序</b>：HIVE 备用路线（直线下到 HIVE 下方 + 终点原地转 180°）。
 *
 * <p>数据在 {@link HiveDownPathJsonData}：起点航向固定 0（蓝方中心对称为 180°），
 * 行进航向与起点是否自适应吸附无关；终点航向为 π（蓝方 0），可直接衔接
 * {@code Route/ParkAfterHiveDown} 的停靠路线。
 */
public final class HiveDownRoutes {

    private HiveDownRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组负责的 {@link RouteKey#HIVE_DOWN} / {@link RouteKey#HIVE_DOWN_FIRST_SEG} /
     *             {@link RouteKey#HIVE_DOWN_REVERSED}
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case HIVE_DOWN:
                return HiveDownPathJsonData.buildPath(team);
            case HIVE_DOWN_FIRST_SEG:
                return team == TeamColor.RED
                        ? HiveDownPathJsonData.buildFirstSegRed()
                        : HiveDownPathJsonData.buildFirstSegBlue();
            case HIVE_DOWN_REVERSED:
                return HiveDownPathJsonData.buildPathReversed(team);
            default:
                throw new IllegalArgumentException("HiveDownRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点（航向 0）。 */
    public static Pose2d startPose() {
        return HiveDownPathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return HiveDownPathJsonData.startPoseBlue();
    }

    /**
     * 备用路线终点（已原地转 180°）：该点用固定参数发射，
     * 见 {@code Action/Score/FixedShootAction.JsonPoint#HIVE_DOWN_START}。
     */
    public static Pose2d endPose(TeamColor team) {
        return team == TeamColor.RED
                ? HiveDownPathJsonData.hiveDownEndRed()
                : HiveDownPathJsonData.hiveDownEndBlue();
    }

    /** 段末停稳开关；正式程序构建前置 {@code false}。 */
    public static void setWaitAtSegmentEnd(boolean wait) {
        HiveDownPathJsonData.WAIT_AT_SEGMENT_END = wait;
    }
}
