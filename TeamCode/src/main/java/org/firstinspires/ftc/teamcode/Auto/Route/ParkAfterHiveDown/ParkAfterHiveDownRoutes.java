package org.firstinspires.ftc.teamcode.Auto.Route.ParkAfterHiveDown;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.ParkAfterHiveDown.ParkAfterHiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/ParkAfterHiveDown} 组的<b>统一调用程序</b>：
 * HIVE 下方发射之后的专用停车路线（3 段，链上无 {@code turnTo} / 原地掉头）。
 *
 * <p>数据在 {@link ParkAfterHiveDownPathJsonData}，3 段（生成文件帧）依次为
 * {@code splineTo → (-8.624332, -28.481795)}、
 * {@code strafeTo → (-8.541225, 30.921955)}、
 * {@code splineTo → (-61.91, 47.446082)}（末段切线 180°）。
 *
 * <p>与 {@code Route/ParkMirrorY} 的区别：本组起点直接取 {@code HiveDownRoutes.endPose(team)}
 * （与 HiveDown 末点接缝 &lt; 0.01 in），一口气跑完全程进格，
 * 不再拆成「先到停靠格外等待点 + 比赛最后 4 s 补末段」的两段式。
 */
public final class ParkAfterHiveDownRoutes {

    private ParkAfterHiveDownRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组只接受 {@link RouteKey#PARK_AFTER_HIVE_DOWN}
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case PARK_AFTER_HIVE_DOWN:
                return ParkAfterHiveDownPathJsonData.buildPath(team);
            default:
                throw new IllegalArgumentException("ParkAfterHiveDownRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点（HIVE 下方备用路线的终点位姿）。 */
    public static Pose2d startPose() {
        return ParkAfterHiveDownPathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return ParkAfterHiveDownPathJsonData.startPoseBlue();
    }

    /** 段末停稳开关；正式程序构建前置 {@code false}。 */
    public static void setWaitAtSegmentEnd(boolean wait) {
        ParkAfterHiveDownPathJsonData.WAIT_AT_SEGMENT_END = wait;
    }
}
