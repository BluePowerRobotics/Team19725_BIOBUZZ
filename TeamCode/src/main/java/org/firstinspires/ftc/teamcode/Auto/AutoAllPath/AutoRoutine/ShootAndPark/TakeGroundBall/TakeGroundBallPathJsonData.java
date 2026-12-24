package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.TakeGroundBall;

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
 * 由 {@code Auto/AutoAllPath/AutoRoutine/ShootAndPark/TakeGroundBall/
 * pathShootAndPark-TakeGroundBall.pp.json} 导出的四段路径：
 * <pre>
 *   line[0] 取球（splineTo / tangent）
 *   line[1] 推球（splineTo / tangent，waitAfterMs = 1500）
 *   line[2] 去发射点（splineTo / linear，reversed，waitAfterMs = 3000）
 *   line[3] 停靠（splineTo / spline，reversed）
 * </pre>
 *
 * <p>坐标换算、蓝方中心对称与轨迹构建继承自 {@link RoutinePathDataBase}；本类只按 JSON
 * <b>line 顺序逐条</b>声明 {@link Seg}，由 {@link PathEngine} 直译成 Road Runner 的
 * {@code splineTo*} 调用，不做贝塞尔复刻、不做采样插点。
 */
public final class TakeGroundBallPathJsonData extends RoutinePathDataBase {

    /** pathShootAndPark-TakeGroundBall 起点：Pedro(59, 8.81968504, 90°) */
    /**
     * 红方起点：JSON startPoint (59, 8.81968504)。
     * 本类只被 MirrorY 系列程序使用，起始航向固定为 0 rad（-90° 经 pedro() 换算）；
     * 蓝方经 {@link #mirror(Pose2d)} 后为 π。
     */
    public static final Pose2d START_POSE = pedro(59, 8.81968504, -90);
    /** 蓝方起点 = 红方起点中心对称 */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** line[0] 终点：Pedro(60.4, 25.3, 90°) */
    private static final Pose2d TAKE_ENTRY_POSE = pedro(60.4, 25.3, 90);
    /** line[1] 终点：Pedro(17.2, 10, -90°) */
    private static final Pose2d TAKE_END_POSE = pedro(17.2, 10, -90);
    /** line[2] 终点（发射点）：Pedro(36, 120, -70°) */
    private static final Pose2d SHOOT_POSE = pedro(36, 120, -70);
    /** line[3] 终点（停靠点）：Pedro(8.84, 96, 0°) */
    private static final Pose2d PARK_END_POSE = pedro(8.84, 96, 0);

    /** 路径轮速上限 (in/s)：长路径档 */
    private static final double MAX_VEL = 54;

    /** 是否按 JSON 的 {@code waitAfterMs} 在段末停顿（实际程序 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private TakeGroundBallPathJsonData() {
    }

    /**
     * 红方完整四段路径（Pedro → RR）。
     *
     * <pre>
     *   line[0] splineTo / tangent ：end(60.4, 25.3) h=90°，切线 90°，waitAfter 0
     *   line[1] splineTo / tangent ：end(17.2, 10) h=-90°，切线 -909090°（≡ -90°），waitAfter 1500
     *   line[2] splineTo / linear  ：end(36, 120) h=-70°，切线 70°，reversed，waitAfter 3000
     *   line[3] splineTo / spline  ：end(8.84, 96) h=0°，切线 180°，reversed，waitAfter 0
     * </pre>
     */
    private static List<Seg> segs() {
        return Arrays.asList(
                Seg.splineTo(HeadingMode.TANGENT, TAKE_ENTRY_POSE, pedroAngle(90)),
                Seg.splineTo(HeadingMode.TANGENT, TAKE_END_POSE, pedroAngle(-909090))
                        .waitAfter(WAIT_AT_SEGMENT_END ? 1.5 : 0.0),
                Seg.splineTo(HeadingMode.LINEAR, SHOOT_POSE, pedroAngle(70))
                        .reversed().waitAfter(WAIT_AT_SEGMENT_END ? 3.0 : 0.0),
                Seg.splineTo(HeadingMode.SPLINE, PARK_END_POSE, pedroAngle(180)).reversed());
    }

    /** 红方完整路径。 */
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

    /** 仅<b>取球段</b>（line[0]）：前往取球点的途中先放下铲子，只跑这一段。 */
    public static Action buildTakeSegOnly(TeamColor teamColor) {
        List<Seg> segs = Collections.singletonList(segs().get(0));
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs, START_POSE)
                : run(MAX_VEL, PathEngine.mirror(segs), START_POSE_BLUE);
    }

    /** 取球段之后（line[1] + line[2] + line[3]）：推球、前往发射点并停靠；调用前先抬起铲子。 */
    public static Action buildAfterTake(TeamColor teamColor) {
        List<Seg> segs = segs().subList(1, 4);
        return teamColor == TeamColor.RED
                ? run(MAX_VEL, segs)
                : run(MAX_VEL, PathEngine.mirror(segs));
    }
}
