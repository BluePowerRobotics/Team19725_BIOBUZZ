package org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkMirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkMirrorY.ShootAndParkMirrorYPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/ShootAndParkMirrorY} 组的<b>统一调用程序</b>：原地发射后单段停靠。
 *
 * <p>本组只有一条路线（{@link RouteKey#SHOOT_AND_PARK_MIRROR_Y}），数据在
 * {@link ShootAndParkMirrorYPathJsonData} 中，蓝方由红方中心对称得到。唯一一段（生成文件帧）：
 * 起点 (-37.822041, 61.85, -90°) → {@code splineToSplineHeading (-61.91, 47.25, 0°, 切线 -180°)}；
 * 无 {@code setReversed}、无 {@code turnTo}。
 */
public final class ShootAndParkMirrorYRoutes {

    private ShootAndParkMirrorYRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组只接受 {@link RouteKey#SHOOT_AND_PARK_MIRROR_Y}
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case SHOOT_AND_PARK_MIRROR_Y:
                return ShootAndParkMirrorYPathJsonData.buildPath(team);
            default:
                throw new IllegalArgumentException("ShootAndParkMirrorYRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点（MirrorY 组，航向 0）。 */
    public static Pose2d startPose() {
        return ShootAndParkMirrorYPathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return ShootAndParkMirrorYPathJsonData.startPoseBlue();
    }

    /** 段末停稳开关；正式程序构建前置 {@code false}。 */
    public static void setWaitAtSegmentEnd(boolean wait) {
        ShootAndParkMirrorYPathJsonData.WAIT_AT_SEGMENT_END = wait;
    }
}
