package org.firstinspires.ftc.teamcode.Auto.Route;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.HiveDown.HiveDownRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.ParkAfterHiveDown.ParkAfterHiveDownRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.ParkMirrorY.ParkMirrorYRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.Routine.RoutineMainRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RoutinePushGroundBall.RoutinePushGroundBallRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkMirrorY.ShootAndParkMirrorYRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkPushGroundBall.PushGroundBallRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.ShootAndParkTakeGroundBall.TakeGroundBallRoutes;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 自动阶段<b>移动路线层的总调用程序</b>：全仓唯一的路线入口。
 *
 * <p>上层（{@code ActionCall} 与 {@code OpModes}）只在这里按 {@link RouteKey} 取路线，
 * <b>不再直接引用任何 {@code *PathJsonData} / {@code path*.java}</b>；路线增删改只动本层与对应组目录。
 *
 * <h3>层次约定</h3>
 * <ul>
 *   <li>组内统一调用程序：{@code Route/<组>/<组>Routes.build(key, team)}，只做「标识 → 段构建」派发，
 *       不含坐标运算；</li>
 *   <li>本类：按 {@link RouteKey} 前缀把请求转给对应组；</li>
 *   <li>几何与数据：{@code *PathJsonData} 照抄 Road Runner 生成文件，蓝方恒为红方中心对称。</li>
 * </ul>
 *
 * <h3>不可破坏的行为约定</h3>
 * <ol>
 *   <li><b>蓝方镜像</b>：位置 {@code (x,y) ↦ (-x,-y)}，航向与切线 {@code ↦ +180°}；</li>
 *   <li><b>起点吸附</b>：复位位姿与固定起点距离 &lt; 1 in 时沿用固定起点
 *       （见 {@code PathEngine.START_SNAP_TOLERANCE_IN}），由数据类内部处理，本层不干预；</li>
 *   <li><b>段末停稳</b>：各组的 {@code WAIT_AT_SEGMENT_END} 仅在可视化/测试时置 {@code true}，
 *       比赛程序构建前置 {@code false}；</li>
 *   <li><b>末速度</b>：取球段 / 推球段到终点必须为 0（数据类内固定）。</li>
 * </ol>
 */
public final class AutoRoutes {

    private AutoRoutes() {
    }

    /**
     * 构建一段可入队的路线 Action。
     *
     * @param key  路线标识，决定取哪一组、哪一段
     * @param team 队伍颜色，决定红方直用 / 蓝方中心对称
     * @return Road Runner {@link Action}，可直接交给 {@code ActionRunner.add(...)}
     */
    public static Action route(RouteKey key, TeamColor team) {
        switch (key) {
            case PARK_SEG1:
            case PARK_SEG2:
            case PARK_LAST_SEG:
            case PARK_FULL:
                return ParkMirrorYRoutes.build(key, team);

            case SHOOT_AND_PARK_MIRROR_Y:
                return ShootAndParkMirrorYRoutes.build(key, team);

            case HIVE_DOWN:
            case HIVE_DOWN_FIRST_SEG:
            case HIVE_DOWN_REVERSED:
                return HiveDownRoutes.build(key, team);

            case PARK_AFTER_HIVE_DOWN:
                return ParkAfterHiveDownRoutes.build(key, team);

            case SP_PUSH_FULL:
            case SP_PUSH_SEG_ONLY:
            case SP_PUSH_TWO_SEGS:
            case SP_PUSH_AFTER:
            case SP_PUSH_PARK:
                return PushGroundBallRoutes.build(key, team);

            case SP_TAKE_FULL:
            case SP_TAKE_SEG_ONLY:
            case SP_TAKE_AFTER:
                return TakeGroundBallRoutes.build(key, team);

            case ROUTINE_TO_SECOND_SHOOT:
            case ROUTINE_CONTINUE:
            case ROUTINE_PARKING:
            case ROUTINE_PARKING_SMART:
            case ROUTINE_3_TO_FIRST:
            case ROUTINE_3_BACK_TO_SECOND:
                return RoutineMainRoutes.build(key, team);

            case ROUTINE_PUSH_TO_SECOND_SHOOT:
            case ROUTINE_PUSH_TO_SECOND_SHOOT_TANGENTIAL:
            case ROUTINE_PUSH_CONTINUE:
            case ROUTINE_PUSH_PARKING:
            case ROUTINE_PUSH_PARKING_SMART:
            case ROUTINE_PUSH_3_TO_FIRST:
            case ROUTINE_PUSH_3_BACK_TO_SECOND:
            case ROUTINE_PUSH_SEG_ONLY:
            case ROUTINE_PUSH_AFTER:
                return RoutinePushGroundBallRoutes.build(key, team);

            default:
                throw new IllegalArgumentException("AutoRoutes 未登记路线 " + key);
        }
    }

    /**
     * 该路线族的起点位姿。
     *
     * <p>红方取各组 {@code startPose()}、蓝方取 {@code startPoseBlue()}（= 红方中心对称）。
     * 这是 OpMode 里唯一允许的「取起点」方式，避免各处重复写镜像公式。
     */
    public static Pose2d startPose(RouteKey key, TeamColor team) {
        switch (key) {
            case PARK_SEG1:
            case PARK_SEG2:
            case PARK_LAST_SEG:
            case PARK_FULL:
                return team == TeamColor.RED
                        ? ParkMirrorYRoutes.startPose()
                        : ParkMirrorYRoutes.startPoseBlue();
            case SHOOT_AND_PARK_MIRROR_Y:
                return team == TeamColor.RED
                        ? ShootAndParkMirrorYRoutes.startPose()
                        : ShootAndParkMirrorYRoutes.startPoseBlue();
            case HIVE_DOWN:
            case HIVE_DOWN_FIRST_SEG:
            case HIVE_DOWN_REVERSED:
                return team == TeamColor.RED
                        ? HiveDownRoutes.startPose()
                        : HiveDownRoutes.startPoseBlue();
            case PARK_AFTER_HIVE_DOWN:
                return team == TeamColor.RED
                        ? ParkAfterHiveDownRoutes.startPose()
                        : ParkAfterHiveDownRoutes.startPoseBlue();
            case SP_PUSH_FULL:
            case SP_PUSH_SEG_ONLY:
            case SP_PUSH_TWO_SEGS:
            case SP_PUSH_AFTER:
            case SP_PUSH_PARK:
                return team == TeamColor.RED
                        ? PushGroundBallRoutes.startPose()
                        : PushGroundBallRoutes.startPoseBlue();
            case SP_TAKE_FULL:
            case SP_TAKE_SEG_ONLY:
            case SP_TAKE_AFTER:
                return team == TeamColor.RED
                        ? TakeGroundBallRoutes.startPose()
                        : TakeGroundBallRoutes.startPoseBlue();
            case ROUTINE_TO_SECOND_SHOOT:
            case ROUTINE_CONTINUE:
            case ROUTINE_PARKING:
            case ROUTINE_PARKING_SMART:
            case ROUTINE_3_TO_FIRST:
            case ROUTINE_3_BACK_TO_SECOND:
                return RoutineMainRoutes.startPose(team);
            case ROUTINE_PUSH_TO_SECOND_SHOOT:
            case ROUTINE_PUSH_TO_SECOND_SHOOT_TANGENTIAL:
            case ROUTINE_PUSH_CONTINUE:
            case ROUTINE_PUSH_PARKING:
            case ROUTINE_PUSH_PARKING_SMART:
            case ROUTINE_PUSH_3_TO_FIRST:
            case ROUTINE_PUSH_3_BACK_TO_SECOND:
            case ROUTINE_PUSH_SEG_ONLY:
            case ROUTINE_PUSH_AFTER:
                return team == TeamColor.RED
                        ? RoutinePushGroundBallRoutes.startPose()
                        : RoutinePushGroundBallRoutes.startPoseBlue();
            default:
                throw new IllegalArgumentException("AutoRoutes 未登记路线 " + key);
        }
    }
}
