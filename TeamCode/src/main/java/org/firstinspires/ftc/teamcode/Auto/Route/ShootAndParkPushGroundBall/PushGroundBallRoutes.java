package org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkPushGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkPushGroundBall.PushGroundBallPathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/ShootAndParkPushGroundBall} 组的<b>统一调用程序</b>：推球 + 停靠路线族。
 *
 * <p>数据在 {@link PushGroundBallPathJsonData}：起点 (-11.75, -61.930315, 90°)（生成文件帧），
 * 共 3 段 —— ①{@code splineTo → (-16.65, -37.35)}（切线 180°，推球段）
 * ②{@code splineTo → (-56.25, -58.45)}（切线 -90°）
 * ③{@code setReversed} + {@code splineToSplineHeading → (-59.55, 25.25)}（切线 180°）。
 * 生成文件里的 {@code waitSeconds(2.5)} 已忽略，段间不停顿。
 *
 * <p>按段调用时注意：
 * 推球段（{@link RouteKey#SP_PUSH_SEG_ONLY}）到达终点<b>末速度为 0</b>，
 * 后续由 {@code Action/Move} 或得分动作接管，不要在推球段上串联高速段。
 */
public final class PushGroundBallRoutes {

    private PushGroundBallRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组负责的 {@code SP_PUSH_*}
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case SP_PUSH_FULL:
                return PushGroundBallPathJsonData.buildPath(team);
            case SP_PUSH_SEG_ONLY:
                return PushGroundBallPathJsonData.buildPushSegOnly(team);
            case SP_PUSH_TWO_SEGS:
                return PushGroundBallPathJsonData.buildPushTwoSegs(team);
            case SP_PUSH_AFTER:
                return PushGroundBallPathJsonData.buildAfterPush(team);
            case SP_PUSH_PARK:
                return PushGroundBallPathJsonData.buildParkSeg(team);
            default:
                throw new IllegalArgumentException("PushGroundBallRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点。 */
    public static Pose2d startPose() {
        return PushGroundBallPathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return PushGroundBallPathJsonData.startPoseBlue();
    }
}
