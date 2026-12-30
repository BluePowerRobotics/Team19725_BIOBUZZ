package org.firstinspires.ftc.teamcode.Auto.Route.ParkAfterHiveDown;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.ParkAfterHiveDown.ParkAfterHiveDownPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/ParkAfterHiveDown} 组的<b>统一调用程序</b>：
 * HIVE 下方发射之后的专用停车路线（2 段、不含掉头）。
 *
 * <p>与 {@code Route/ParkMirrorY} 的区别：本组从 {@code HiveDownRoutes.endPose(team)}
 * 出发、直接进格，不再走「等待点 + 最后 4 s 进位」的两段式。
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
