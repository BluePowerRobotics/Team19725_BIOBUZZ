package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.TakeGroundBall;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Arrays;
import java.util.List;

/**
 * 由 {@code Auto/AutoAllPath/AutoRoutine/ShootAndPark/TakeGroundBall/
 * pathShootAndPark-TakeGroundBall.pp.json} 导出的三段路径：
 * <pre>
 *   line[0] 推球段（tangential，waitAfterMs = 1500）
 *   line[1] 去发射点（linear -90°→-70°，waitAfterMs = 3000）
 *   line[2] 停靠段（linear -70°→0°，waitAfterMs = 0）
 * </pre>
 *
 * <p>坐标系转换：
 * <pre>
 *   x_rr       = 72 - y_pedro
 *   y_rr       = x_pedro - 72
 *   heading_rr = heading_pedro + 90°     （忽略 heading.reverse）
 * </pre>
 *
 * <p><b>渲染方式</b>：本类只声明「控制点 + heading 类型 + 段末停顿」，实际轨迹由
 * {@link PathEngine} 按 {@link PathEngine#USE_TYPED_SPLINE} 生成两版之一：
 * <ul>
 *   <li>{@code false}（<b>正式版默认</b>）→ 4 in 弧长采样折线；</li>
 *   <li>{@code true} → 区分 heading 类型的 splineTo（弦切线）。</li>
 * </ul>
 *
 * <p><b>蓝方</b>：由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}）。
 */
public final class TakeGroundBallPathJsonData extends RoutinePathDataBase {

    /** JSON 设计起点：Pedro(59, 8.81968504, 90°) → RR(63.18, -13, 180°) */
    public static final Pose2d START_POSE = pedro(59, 8.81968504, 90);
    /** 蓝方起点 = 红方起点中心对称 → RR(-63.18, 13, 0°) */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    private static final double WAIT_1500_SEC = 1.5;
    private static final double WAIT_3000_SEC = 3.0;

    /** 路径轮速上限 (in/s)：长路径档 */
    private static final double MAX_VEL = 54;

    /** 是否在各段终点按 JSON waitAfterMs 停顿（实际程序设 false）。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private TakeGroundBallPathJsonData() {
    }

    /**
     * 红方完整三段路径（Pedro → RR）。
     *
     * <pre>
     * line[0] tangential：C(59,21)→(51,-13)、C(60,39)→(33,-12)、C(34,37)→(35,-38)、
     *                     C(13.11,25)→(47,-58.89)、E(13.11,10)→(62,-58.89)；段末停 1.5 s
     * line[1] linear -90°→-70°（RR 0°→20°）：C(14,25)→(47,-58)、C(29,37)→(35,-43)、
     *                     C(8,83)→(-11,-64)、C(35,96)→(-24,-37)、E(36,120)→(-48,-36)；段末停 3 s
     * line[2] linear -70°→0°（RR 20°→90°）：C(37,100)→(-28,-35)、C(29,96)→(-24,-43)、
     *                     E(8.84,96)→(-24,-63.16)
     * </pre>
     */
    private static List<PathEngine.Seg> segs() {
        double wait1 = WAIT_AT_SEGMENT_END ? WAIT_1500_SEC : 0;
        double wait2 = WAIT_AT_SEGMENT_END ? WAIT_3000_SEC : 0;
        return Arrays.asList(
                PathEngine.Seg.tangential(
                        new Pose2d(new Vector2d(62, -58.89), Math.toRadians(270)),
                        new Vector2d(51, -13), new Vector2d(33, -12),
                        new Vector2d(35, -38), new Vector2d(47, -58.89)).waitAfter(wait1),
                PathEngine.Seg.linearFrom(0,
                        new Pose2d(new Vector2d(-48, -36), Math.toRadians(20)),
                        new Vector2d(47, -58), new Vector2d(35, -43),
                        new Vector2d(-11, -64), new Vector2d(-24, -37)).waitAfter(wait2),
                PathEngine.Seg.linear(
                        new Pose2d(new Vector2d(-24, -63.16), Math.toRadians(90)),
                        new Vector2d(-28, -35), new Vector2d(-24, -43)));
    }

    /** 红方完整三段路径。 */
    public static Action buildPathRed() {
        return run(MAX_VEL, segs(), START_POSE);
    }

    /** 蓝方完整三段路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(MAX_VEL, PathEngine.mirror(segs()), START_POSE_BLUE);
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
