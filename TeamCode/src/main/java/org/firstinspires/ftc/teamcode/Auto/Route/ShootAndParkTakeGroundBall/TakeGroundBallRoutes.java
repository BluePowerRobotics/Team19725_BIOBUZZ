package org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkTakeGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkTakeGroundBall.TakeGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/ShootAndParkTakeGroundBall} 组的<b>统一调用程序</b>：取球 + 停靠路线族。
 *
 * <p>数据在 {@link TakeGroundBallPathJsonData}。取球段
 * （{@link RouteKey#SP_TAKE_SEG_ONLY}）到达终点<b>末速度为 0</b>，便于就地吸球。
 */
public final class TakeGroundBallRoutes {

    private TakeGroundBallRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组负责的 {@code SP_TAKE_*}
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case SP_TAKE_FULL:
                return TakeGroundBallPathJsonData.buildPath(team);
            case SP_TAKE_SEG_ONLY:
                return TakeGroundBallPathJsonData.buildTakeSegOnly(team);
            case SP_TAKE_AFTER:
                return TakeGroundBallPathJsonData.buildAfterTake(team);
            default:
                throw new IllegalArgumentException("TakeGroundBallRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点。 */
    public static Pose2d startPose() {
        return TakeGroundBallPathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return TakeGroundBallPathJsonData.startPoseBlue();
    }
}
