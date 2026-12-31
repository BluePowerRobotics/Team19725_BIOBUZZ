package org.firstinspires.ftc.teamcode.Auto.Route.HiveDown;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.HiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/HiveDown} 组的<b>统一调用程序</b>：HIVE 备用路线（横穿场地下到 HIVE 下方，3 段，无原地掉头）。
 *
 * <p>数据在 {@link HiveDownPathJsonData}，3 段（生成文件帧）依次为
 * {@code splineToLinearHeading → (-7.616132, 31.54758)}、
 * {@code strafeTo → (-8.326215, -29.019228)}、
 * {@code strafeToLinearHeading → (-32.745869, -55.816756)}。
 * 生成文件该链<b>没有</b> {@code turnTo}：末段自己把航向转到 +90°（下发帧 180° 红 / 0° 蓝），
 * 恰好就是 {@code Route/ParkAfterHiveDown} 的起点航向，两条路线可无缝衔接。
 *
 * <p>起点航向 -90°（生成文件帧）经 {@code toFieldFrame} 的 +90° 变换后为 0°（红）/ 180°（蓝），
 * 不再强制覆写成 0°；行进航向与起点是否自适应吸附无关。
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
     * 备用路线终点（航向来自末段 {@code strafeToLinearHeading}，链上<b>没有</b> {@code turnTo}）：该点用固定参数发射，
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
