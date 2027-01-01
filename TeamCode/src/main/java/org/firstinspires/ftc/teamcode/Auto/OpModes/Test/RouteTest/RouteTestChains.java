package org.firstinspires.ftc.teamcode.Auto.OpModes.Test.RouteTest;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.Route.AutoRoutes;
import org.firstinspires.ftc.teamcode.Auto.Route.RouteKey;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

/**
 * 固定路径链目录：把 9 条「固定路径」按真实程序用到的 {@link RouteKey} 顺序串成链。
 *
 * <p>本类<b>只有 RouteKey，没有任何坐标</b>——几何、起点、蓝方镜像全部由
 * {@link AutoRoutes#route} / {@link AutoRoutes#startPose} 在运行时从
 * {@code Auto/Route/*PathJsonData}（最终来自 {@code path*.java} 的 POINTS）取，
 * 因此改了路径文件或路径数据类，本测试自动同步。
 *
 * <p><b>链顺序</b>：按「前一链终点 → 后一链起点」直线切换的总距离 + 与 Hive 矩形的最小
 * 间隙共同优化得到（切换总长 352.6 in，全程最小 Hive 间隙 16.7 in > 机器人对角半长 12.28 in）。
 * 起点链 {@code ShootAndParkPushGroundBall} 的起点即 {@code HypParams.startPoseRed}（蓝方镜像）。
 *
 * <p>与真实程序的段序列对应关系：
 * <ul>
 *   <li>ParkMirrorY：{@code PARK_SEG1 → PARK_SEG2}（ParkOnlyMirrorYBase）</li>
 *   <li>ShootAndParkMirrorY：{@code SHOOT_AND_PARK_MIRROR_Y}</li>
 *   <li>HiveDown：{@code HIVE_DOWN}</li>
 *   <li>ParkAfterHiveDown：{@code PARK_AFTER_HIVE_DOWN}</li>
 *   <li>ShootAndParkPushGroundBall：{@code SP_PUSH_TWO_SEGS → SP_PUSH_PARK}（PushGroundBallBase）</li>
 *   <li>ShootAndParkTakeGroundBall：{@code SP_TAKE_SEG_ONLY → SP_TAKE_AFTER}（TakeGroundBallMirrorYBase）</li>
 *   <li>Routine / path1：{@code ROUTINE_TO_SECOND_SHOOT → ROUTINE_CONTINUE → ROUTINE_PARKING}</li>
 *   <li>Routine / Path3new：{@code ROUTINE_3_TO_FIRST → ROUTINE_3_BACK_TO_SECOND}</li>
 *   <li>RoutinePushGroundBall：{@code ROUTINE_PUSH_TO_SECOND_SHOOT → ROUTINE_PUSH_CONTINUE → ROUTINE_PUSH_PARKING}</li>
 * </ul>
 */
public final class RouteTestChains {

    /** 一条固定路径链：名字 + 按顺序的路线键（首键也是起点位姿的来源）。 */
    public static final class Chain {
        public final String name;
        public final RouteKey[] keys;

        public Chain(String name, RouteKey... keys) {
            this.name = name;
            this.keys = keys;
        }

        /** 该链的设计起点（= 首段路线的 startPose，蓝方自动镜像）。 */
        public Pose2d startPose(TeamColor team) {
            return AutoRoutes.startPose(keys[0], team);
        }
    }

    /**
     * 9 条固定路径（已按切换距离 + Hive 间隙重排）。
     *
     * <p>切换顺序与距离（红方，生成文件帧，in）：
     * <pre>
     *   PushGroundBall (起点 RR 63.18,-13,180°)
     *     → ParkAfterHiveDown   83.7
     *     → ShootAndParkMirrorY 23.1
     *     → ParkMirrorY         23.2
     *     → Routine/Path3new    16.9
     *     → HiveDown             8.0
     *     → Routine/path1       15.3
     *     → TakeGroundBall      91.2
     *     → RoutinePushGroundBall 91.2
     * </pre>
     * 最小 Hive 间隙 16.7 in（Hive 矩形 + 对角半长 12.28 in 的余量 4.4 in）。
     */
    public static final Chain[] ALL = new Chain[] {
            new Chain("ShootAndParkPushGroundBall",
                    RouteKey.SP_PUSH_TWO_SEGS, RouteKey.SP_PUSH_PARK),
            new Chain("ParkAfterHiveDown",
                    RouteKey.PARK_AFTER_HIVE_DOWN),
            new Chain("ShootAndParkMirrorY",
                    RouteKey.SHOOT_AND_PARK_MIRROR_Y),
            new Chain("ParkMirrorY",
                    RouteKey.PARK_SEG1, RouteKey.PARK_SEG2),
            new Chain("Routine_Path3new",
                    RouteKey.ROUTINE_3_TO_FIRST, RouteKey.ROUTINE_3_BACK_TO_SECOND),
            new Chain("HiveDown",
                    RouteKey.HIVE_DOWN),
            new Chain("Routine_path1",
                    RouteKey.ROUTINE_TO_SECOND_SHOOT, RouteKey.ROUTINE_CONTINUE,
                    RouteKey.ROUTINE_PARKING),
            new Chain("ShootAndParkTakeGroundBall",
                    RouteKey.SP_TAKE_SEG_ONLY, RouteKey.SP_TAKE_AFTER),
            new Chain("RoutinePushGroundBall",
                    RouteKey.ROUTINE_PUSH_TO_SECOND_SHOOT, RouteKey.ROUTINE_PUSH_CONTINUE,
                    RouteKey.ROUTINE_PUSH_PARKING),
    };

    private RouteTestChains() {
    }
}
