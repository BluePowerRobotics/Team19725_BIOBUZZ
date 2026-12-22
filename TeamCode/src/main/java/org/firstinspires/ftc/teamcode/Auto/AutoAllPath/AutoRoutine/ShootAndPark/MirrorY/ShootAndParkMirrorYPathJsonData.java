package org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.ShootAndPark.MirrorY;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.PathBuild.PathEngine;
import org.firstinspires.ftc.teamcode.Auto.AutoAllPath.AutoRoutine.Routine.RoutineBasicPath.RoutinePathDataBase;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;

import java.util.Collections;
import java.util.List;

/**
 * 由 {@code Auto/AutoAllPath/AutoRoutine/ShootAndPark/MirrorY/pathShootAndParkMirrorY.pp.json}
 * 导出的停靠路径数据。
 *
 * <p>该 JSON 为 <b>Pedro Pathing</b> 坐标系（原点场地左下、144×144 in），本类按
 * <pre>
 *   x_rr       = 72 - y_pedro
 *   y_rr       = x_pedro - 72
 *   heading_rr = heading_pedro + 90°     （忽略 heading.reverse）
 * </pre>
 * 转换到 Road Runner 场坐标系。
 *
 * <p><b>渲染方式</b>：本类只声明「控制点 + heading 类型」，实际轨迹由 {@link PathEngine}
 * 按 {@link PathEngine#USE_TYPED_SPLINE} 生成两版之一（正式版默认 4 in 弧长采样折线）。
 *
 * <p><b>蓝方</b>：由红方段列表经 {@link PathEngine#mirror(List)} 中心对称得到
 * （{@code (x,y) ↦ (-x,-y)}，{@code heading ↦ +180°}）。
 *
 * <p>起点一般在 {@code HypParams.startPoseRedMirrorY / startPoseBlueMirrorY}，
 * 本类的路径从<b>当前位姿</b>出发构建，可与「原地发射 → 等待」后的机器人位置平滑拼接。
 */
public final class ShootAndParkMirrorYPathJsonData extends RoutinePathDataBase {

    /** JSON 设计起点：Pedro(62, 132.18031496, 90°) → RR(-60.18, -10, 180°) */
    public static final Pose2d START_POSE = pedro(62, 132.18031496, 90);
    /** 蓝方起点 = 红方起点中心对称 → RR(60.18, 10, 0°) */
    public static final Pose2d START_POSE_BLUE = mirror(START_POSE);

    /** 停靠路径轮速上限 (in/s)：单段曲线，走短路径档 */
    private static final double PARK_MAX_VEL = 47;

    /** JSON line[0].waitAfterMs = 0，此开关仅为与兄弟类对齐；设 true 也无实际停顿。 */
    public static boolean WAIT_AT_SEGMENT_END = false;

    private ShootAndParkMirrorYPathJsonData() {
    }

    /**
     * 红方 MirrorY 单段停靠路径（Pedro → RR）。
     *
     * <pre>
     *   line[0] constant 0°→RR 90°：control(50,118)→(-46,-22)、control(29,118)→(-46,-43)
     *                                end(8.84,118)→(-46,-63.16)，航向 90°
     * </pre>
     * 进场航向为 0°（startPoseRedMirrorY），故用等值 linear 表达「先转到 90° 再保持」。
     */
    private static List<PathEngine.Seg> segsMirrorY() {
        return Collections.singletonList(
                PathEngine.Seg.linearFrom(90,
                        new Pose2d(new Vector2d(-46, -63.16), Math.toRadians(90)),
                        new Vector2d(-46, -22), new Vector2d(-46, -43)));
    }

    /** 红方 MirrorY 单段停靠路径。 */
    public static Action buildPathRed() {
        return run(PARK_MAX_VEL, segsMirrorY(), START_POSE);
    }

    /** 蓝方 MirrorY 单段停靠路径（红方中心对称）。 */
    public static Action buildPathBlue() {
        return run(PARK_MAX_VEL, PathEngine.mirror(segsMirrorY()), START_POSE_BLUE);
    }

    /** 根据 TeamColor 一键派发。 */
    public static Action buildPath(TeamColor teamColor) {
        return teamColor == TeamColor.RED ? buildPathRed() : buildPathBlue();
    }
}
