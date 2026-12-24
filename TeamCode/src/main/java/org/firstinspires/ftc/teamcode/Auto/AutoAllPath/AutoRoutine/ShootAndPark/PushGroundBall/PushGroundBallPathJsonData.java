package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.PushGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.HeadingMode;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine.Seg;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * 由 {@code Auto/AutoAllPath/AutoRoutine/ShootAndPark/PushGroundBall/
 * pathShootAndPark-PushGroundBall.pp.json} 导出的「推球 + 停靠」三段路径：
 * <pre>
 *   line[0] 推球（splineTo / tangent）
 *   line[1] 继续推球（splineTo / tangent，waitAfterMs = 2500）
 *   line[2] 停靠（splineTo / spline，reversed）
 * </pre>
 *
 * <p>坐标换算、蓝方中心对称与轨迹构建继承自 {@link RoutinePathDataBase}；本类只按 JSON
 * <b>line 顺序逐条</b>声明 {@link Seg}，由 {@link PathEngine} 直译成 Road Runner 的
 * {@code splineTo*} 调用，不做贝塞尔复刻、不做采样插点。
 */
public final class PushGroundBallPathJsonData extends RoutinePathDataBase {

    /** pathShootAndPark-PushGroundBall 起点：Pedro(59, 8.81968504, 90°) */
    /**
     * 红方起点：JSON startPoint (59, 8.81968504)。
     * 本类只被 MirrorY 系列程序使用，起始航向固定为 0 rad（-90° 经 pedro() 换算）；
     * 蓝方经 {@link #mirror(Pose2d)} 后为 π。
     */
    public static final Pose2d START_POSE = pedro(59, 8.81968504, -90);
    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** line[0] 终点：Pedro(54.1, 33.4, 180°) */
    private static final Pose2d PUSH_ENTRY_POSE = pedro(54.1, 33.4, 180);
    /** line[1] 终点：Pedro(14.5, 10, 0°) */
    private static final Pose2d PUSH_END_POSE = pedro(14.5, 10, 0);
    /** line[2] 终点（停靠点）：Pedro(11.2, 96, 0°) */
    private static final Pose2d PARK_END_POSE = pedro(11.2, 96, 0);

    /** 路径轮速上限 (in/s)：长路径档 */
    private static final double MAX_VEL = 54;

    /** 是否按 JSON 的 {@code waitAfterMs} 在段末停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = true;

    private PushGroundBallPathJsonData() {
    }

    /**
     * 红方完整路径（Pedro → RR）。
     *
     * <pre>
     *   line[0] splineTo / tangent ：end(54.1, 33.4) h=180°，切线 180°，waitAfter 0
     *   line[1] splineTo / tangent ：end(14.5, 10) h=0°，切线 -90°，waitAfter 2500
     *   line[2] splineTo / spline  ：end(11.2, 96) h=0°，切线 180°，reversed，waitAfter 0
     * </pre>
     */
    private static List<Seg> segs() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, PUSH_ENTRY_POSE, pedroAngle(180)),
                Seg.splineTo(HeadingMode.TANGENT, PUSH_END_POSE, pedroAngle(-90))
                        .waitAfter(WAIT_AT_SEGMENT_END ? 2.5 : 0.0),
                Seg.splineTo(HeadingMode.SPLINE, PARK_END_POSE, pedroAngle(180)).reversed());
    }

    /** 红方完整路径：line[0] + line[1] + line[2]。 */
    public static Action buildPathRed() {
        return run(MAX_VEL, segs(), START_POSE);
    }

    /** 蓝方完整路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(MAX_VEL, PathEngine.mirror(segs()), START_POSE_BLUE);
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }

    /** 仅<b>推球段</b>（line[0]）：前往取球点的途中先放下铲子，只跑这一段。 */
    public static Action buildPushSegOnly(TeamColor teamColor) {
        List<Seg> segs = Collections.singletonList(segs().get(0));
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs, START_POSE)
                : run(MAX_VEL, PathEngine.mirror(segs), START_POSE_BLUE);
    }

    /** 推球段之后（line[1] + line[2]）：继续推球并停靠；调用前先抬起铲子。 */
    public static Action buildAfterPush(TeamColor teamColor) {
        List<Seg> segs = segs().subList(1, 3);
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs)
                : run(MAX_VEL, PathEngine.mirror(segs));
    }
}
