package org.firstinspires.ftc.teamcode.Auto.Route.RoutinePushGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePushGroundBall.Routine_PushGroundBall_PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/RoutinePushGroundBall} 组的<b>统一调用程序</b>：固定路线 + 推球。
 *
 * <p>数据在 {@link Routine_PushGroundBall_PathJsonData}：起点 (-29.15, -61.930315, 90°)（生成文件帧），
 * 共 9 个动作 ——
 * ①{@code splineToSplineHeading → (-9.05, -45.75)}（切线 100°，推球段）
 * ②{@code splineTo → (-57.64, -56.85)}（切线 -90°）
 * ③{@code setReversed} + {@code splineToSplineHeading → (-57.64, -24.15)}（切线 180°）
 * ④{@code strafeToLinearHeading → (-40.55, 54.35, -70°)} ⑤{@code turnTo(90°)}
 * ⑥{@code setReversed} + {@code splineToSplineHeading → (-24.75, 56.05)}（切线 90°）
 * ⑦{@code strafeToLinearHeading → (-38.75, 51.05, -75°)} ⑧{@code turnTo(20°)}
 * ⑨{@code setReversed} + {@code splineToSplineHeading → (-61.91, 25.25)}（切线 180°）。
 * 生成文件里的 {@code waitSeconds} 一律忽略，段间不停顿。
 *
 * <p>推球段
 * （{@link RouteKey#ROUTINE_PUSH_SEG_ONLY}）到终点末速度为 0，推完再由
 * {@link RouteKey#ROUTINE_PUSH_AFTER} 接回发射点。
 */
public final class RoutinePushGroundBallRoutes {

    private RoutinePushGroundBallRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组负责的 {@code ROUTINE_PUSH_*}
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case ROUTINE_PUSH_TO_SECOND_SHOOT:
                return Routine_PushGroundBall_PathJsonData.buildPathToSecondShoot(team);
            case ROUTINE_PUSH_TO_SECOND_SHOOT_TANGENTIAL:
                return team == TeamColor.RED
                        ? Routine_PushGroundBall_PathJsonData.buildPathToSecondShootTangential()
                        : Routine_PushGroundBall_PathJsonData.buildPathToSecondShootTangentialBlue();
            case ROUTINE_PUSH_CONTINUE:
                return Routine_PushGroundBall_PathJsonData.buildPathContinue(team);
            case ROUTINE_PUSH_PARKING:
                return Routine_PushGroundBall_PathJsonData.buildPathParking(team);
            case ROUTINE_PUSH_PARKING_SMART:
                return Routine_PushGroundBall_PathJsonData.buildPathParkingSmart(team);
            case ROUTINE_PUSH_3_TO_FIRST:
                return Routine_PushGroundBall_PathJsonData.buildPath3ToFirstShoot(team);
            case ROUTINE_PUSH_3_BACK_TO_SECOND:
                return Routine_PushGroundBall_PathJsonData.buildPath3BackToSecondShoot(team);
            case ROUTINE_PUSH_SEG_ONLY:
                return Routine_PushGroundBall_PathJsonData.buildPushSegOnly(team);
            case ROUTINE_PUSH_AFTER:
                return Routine_PushGroundBall_PathJsonData.buildAfterPushToSecondShoot(team);
            default:
                throw new IllegalArgumentException("RoutinePushGroundBallRoutes 不处理路线 " + key);
        }
    }

    /** 红方起点。 */
    public static Pose2d startPose() {
        return Routine_PushGroundBall_PathJsonData.startPose();
    }

    /** 蓝方起点 = 红方起点中心对称。 */
    public static Pose2d startPoseBlue() {
        return Routine_PushGroundBall_PathJsonData.startPoseBlue();
    }

    /** 本组程序统一的数据类默认值：<b>段末不停顿</b>（推球段末速度 0 由路线本身保证）。 */
    public static void applyProgramDefaults() {
        Routine_PushGroundBall_PathJsonData.WAIT_AT_SEGMENT_END = false;
    }
}
