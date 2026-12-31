package org.firstinspires.ftc.teamcode.Auto.Route.Routine;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.Routine.AutoRoutine_PathJsonData;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * {@code Route/Routine} 组的<b>统一调用程序</b>：固定路线主序列（{@code path1} / {@code path3new}）。
 *
 * <p>数据在 {@link AutoRoutine_PathJsonData}，几何照抄 Road Runner 生成文件，蓝方由红方中心对称得到。
 *
 * <p>与 {@code Route/RoutinePushGroundBall} 的区别：本组不含推球段，只做纯行驶序列：
 * <ul>
 *   <li>{@code path1}（起点 (-18.75, -61.930315, 90°)）：5 段 + 1 个 {@code turnTo(10°)} ——
 *       {@code splineToLinearHeading → (-54.534661, -26.75)}、
 *       {@code strafeToSplineHeading → (-34.05, 51.35)}、{@code → (-24.75, 56.85)}、
 *       {@code → (-10.929365, 46.25)}、{@code turnTo(10°)}，
 *       末段 {@code setReversed} + {@code splineToSplineHeading → (-61.91, 25.25)}（切线 180°）；</li>
 *   <li>{@code path3new}（起点 (-40.55, 54.35, -70°)）：2 段 {@code strafeToSplineHeading} ——
 *       {@code → (-46.75, -2.45, 75°)}、{@code → (-33.25, -55.25, 75°)}，<b>无</b> {@code setReversed}；
 *       回程按「原路逆行」推导。</li>
 * </ul>
 * 以上坐标均为生成文件帧；生成文件里的 {@code waitSeconds} 一律忽略，不产生停顿。
 *
 * <p>本组的固定途经点车道见 {@code RoutineRoutes}（外车道 / Hive 正下方走廊）。
 */
public final class RoutineMainRoutes {

    private RoutineMainRoutes() {
    }

    /**
     * 按路线标识构建一段可入队 Action。
     *
     * @param key  本组负责的 {@code ROUTINE_*}（不含 {@code ROUTINE_PUSH_*}）
     * @param team 队伍颜色
     */
    public static Action build(RouteKey key, TeamColor team) {
        switch (key) {
            case ROUTINE_TO_SECOND_SHOOT:
                return AutoRoutine_PathJsonData.buildPathToSecondShoot(team);
            case ROUTINE_CONTINUE:
                return AutoRoutine_PathJsonData.buildPathContinue(team);
            case ROUTINE_PARKING:
                return AutoRoutine_PathJsonData.buildPathParking(team);
            case ROUTINE_PARKING_SMART:
                return AutoRoutine_PathJsonData.buildPathParkingSmart(team);
            case ROUTINE_3_TO_FIRST:
                return AutoRoutine_PathJsonData.buildPath3ToFirstShoot(team);
            case ROUTINE_3_BACK_TO_SECOND:
                return AutoRoutine_PathJsonData.buildPath3BackToSecondShoot(team);
            default:
                throw new IllegalArgumentException("RoutineMainRoutes 不处理路线 " + key);
        }
    }

    /** 指定颜色的起点位姿。 */
    public static Pose2d startPose(TeamColor team) {
        return AutoRoutine_PathJsonData.startPose(team);
    }

    /**
     * 本组程序统一的数据类默认值：<b>段末不停顿</b>——每段终点直接接下一个 Action
     * （如原地瞄准发射），不再做停稳确认。
     */
    public static void applyProgramDefaults() {
        AutoRoutine_PathJsonData.WAIT_AT_SEGMENT_END = false;
    }
}
