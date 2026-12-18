package org.firstinspires.ftc.teamcode.Auto.AutoAllPath;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

/**
 * 由 {@code Auto/AutoAllPath/path1.pp.json} 与 {@code path3new.pp.json} 导出的路径数据。
 *
 * <p>两个 JSON 均为 <b>Pedro Pathing</b> 坐标系（原点场地左下、144×144 in），本类按
 * {@code Auto/PedroPaths.md} 的约定在<b>构造期就转换为 Road Runner 场坐标系</b>：
 * <pre>
 *   x_rr      = 72 - y_pedro
 *   y_rr      = x_pedro - 72
 *   heading_rr = heading_pedro + 90°
 * </pre>
 *
 * <p><b>关于 {@code heading.reverse}</b>：按 {@code PedroPaths.md} 的约定，JSON 中的
 * {@code reverse} 只是「沿路径反向行驶」的元数据，headings 数值本身已经是绝对航向，
 * 因此本类<b>直接采用转换后的航向、忽略 reverse</b>，全程用 {@code strafeToLinearHeading}
 * 正向拼接（与项目既有路径构建方式一致）。
 *
 * <p><b>关于每段 {@code waitAfterMs}</b>：JSON 中每个 line 自带 {@code waitAfterMs}，
 * 本类在对应 line 走完后用 {@code waitSeconds} 复刻该等待，不再使用统一的段间停顿。
 *
 * <p>每条路径从<b>当前位姿</b>（{@link RobotPosition#getPose2d()}）出发构建，可安全拼接。
 */
public final class PathJsonData {

    // =====================================================================
    // 关键位姿（已从 Pedro 坐标转换为 RoadRunner 场坐标，单位英寸 / 弧度）
    // 注释中的 (x,y,headingDeg) 为 Pedro 原始值，便于与 JSON 对照。
    // =====================================================================

    /** path1.pp.json startPoint：(59, 8.81968504, 90°) */
    public static final Pose2d START_POSE =
            new Pose2d(72 - 8.81968504, 59 - 72, Math.toRadians(90 + 90));

    /** 第二发射点 = path1.pp.json line[1] 终点：(36, 115, -70°) */
    public static final Pose2d SECOND_SHOOT_POSE =
            new Pose2d(72 - 115, 36 - 72, Math.toRadians(-70 + 90));

    /** path1.pp.json 终点 = line[4] 终点：(8.84, 96) */
    public static final Pose2d PATH_END_POSE =
            new Pose2d(72 - 96, 8.84 - 72, Math.toRadians(90));

    /** 第一发射点 = path3new.pp.json line[0] 终点：(45, 21, 75°) */
    public static final Pose2d FIRST_SHOOT_POSE =
            new Pose2d(72 - 21, 45 - 72, Math.toRadians(75 + 90));

    /** line[0] / line[2] 的 waitAfterMs（2500ms）对应的等待秒数 */
    private static final double WAIT_2500_SEC = 2.5;
    /** line[1] / line[3] 的 waitAfterMs（3000ms）对应的等待秒数 */
    private static final double WAIT_3000_SEC = 3.0;

    /** 长路径速度上限 (in/s)：path3new、line[0]/line[1]/line[4] */
    private static final double LONG_PATH_MAX_VEL = 54;
    /** 短路径速度上限 (in/s)：line[2]/line[3] */
    private static final double SHORT_PATH_MAX_VEL = 47;

    private PathJsonData() {
    }

    /**
     * 从当前位姿创建 builder：末速 0，走<b>时间最优梯形速度曲线</b>——
     * 以最大加速度升到最大速度、再以最大反向加速度减速到停止，使单段路径移动时间最短。
     *
     * @param maxVel 本路径的轮速上限 (in/s)
     */
    private static TrajectoryActionBuilder builder(double maxVel) {
        Pose2d start = RobotPosition.getInstance().getPose2d();
        return RobotPosition.getInstance().getDrive()
                .actionBuilder(start, 0.0, maxVel);
    }

    // =====================================================================
    // path1.pp.json 各段
    // =====================================================================

    /**
     * path1.pp.json line[0] + line[1]：起点 → 第二发射点 (36, 115)。
     *
     * <pre>
     *   line[0]: control(44,27) → control(34,37) → end(13.11,48)   heading 90°→180°，waitAfter 2500ms
     *   line[1]: Pen Stroke end(36,115)                            heading 180°→-70°，waitAfter 3000ms
     * </pre>
     */
    public static Action buildPathToSecondShoot() {
        return builder(LONG_PATH_MAX_VEL)
                // 控制点 1 (44, 27)，航向取 90°→180° 中点的转换值 ≈ -135°
                .strafeToLinearHeading(new Vector2d(72 - 27, 44 - 72), Math.toRadians(-135))
                // 控制点 2 (34, 37)，航向过渡 ≈ -110°
                .strafeToLinearHeading(new Vector2d(72 - 37, 34 - 72), Math.toRadians(-110))
                // line[0] 终点 (13.11, 48)，航向 180°→270°（即 -90°）
                .strafeToLinearHeading(new Vector2d(72 - 48, 13.11 - 72), Math.toRadians(-90))
                // line[0] waitAfterMs = 2500ms
                .waitSeconds(WAIT_2500_SEC)
                // line[1] 终点 (36, 115) = 第二发射点，航向 -70°→20°
                .strafeToLinearHeading(SECOND_SHOOT_POSE.position, SECOND_SHOOT_POSE.heading.toDouble())
                // line[1] waitAfterMs = 3000ms
                .waitSeconds(WAIT_3000_SEC)
                .build();
    }

    /**
     * path1.pp.json line[2] + line[3]：第二发射点 → line[3] 终点 (48,113)。
     *
     * <pre>
     *   line[2]: (36,115) → (48,128)   constant 90°（reverse，忽略），waitAfter 2500ms
     *   line[3]: (48,128) → (48,113)   piecewise 90°→-75°（reverse，忽略），waitAfter 3000ms
     * </pre>
     */
    public static Action buildPathContinue() {
        return builder(SHORT_PATH_MAX_VEL)
                // line[2] 终点 (48, 128)，航向 90°→180°
                .strafeToLinearHeading(new Vector2d(72 - 128, 48 - 72), Math.toRadians(180))
                // line[2] waitAfterMs = 2500ms
                .waitSeconds(WAIT_2500_SEC)
                // line[3] 终点 (48, 113)，航向 180°→15°
                .strafeToLinearHeading(new Vector2d(72 - 113, 48 - 72), Math.toRadians(15))
                // line[3] waitAfterMs = 3000ms
                .waitSeconds(WAIT_3000_SEC)
                .build();
    }

    /**
     * path1.pp.json line[4]：停靠段（最后一段）。
     *
     * <pre>
     *   line[4]: (48,113) → (8.84,96)   tangential（reverse，忽略），控制点 (34,100)、(24,96)
     * </pre>
     *
     * <p>终点即 {@link #PATH_END_POSE}（path1.pp.json 的最终停靠位姿）。waitAfterMs=0，无额外停顿。
     */
    public static Action buildPathParking() {
        return builder(LONG_PATH_MAX_VEL)
                // 控制点 1 (34, 100) 作折线必经点，航向过渡 ≈ 45°
                .strafeToLinearHeading(new Vector2d(72 - 100, 34 - 72), Math.toRadians(45))
                // 控制点 2 (24, 96) 作折线必经点，航向过渡 ≈ 70°
                .strafeToLinearHeading(new Vector2d(72 - 96, 24 - 72), Math.toRadians(70))
                // line[4] 终点 (8.84, 96)，航向 90°
                .strafeToLinearHeading(PATH_END_POSE.position, PATH_END_POSE.heading.toDouble())
                .build();
    }

    // =====================================================================
    // path3new.pp.json（第二发射点 ↔ 第一发射点，往返）
    // 用途：第一次到达第二发射点时，若 Limelight 判定 HIVE 不在抬升侧，
    //       则走此路径「不经过 HIVE 底部」绕行前往第一发射点发射。
    // =====================================================================

    /**
     * path3new.pp.json line[0]：第二发射点 (36,115) → 第一发射点 (45,21)。
     *
     * <pre>
     *   control (26,93) → control (24,66) → control (15,42) → end (45,21)   constant 75°
     * </pre>
     */
    public static Action buildPath3ToFirstShoot() {
        return builder(LONG_PATH_MAX_VEL)
                // 控制点 1 (26, 93)，constant 航向 165°
                .strafeToLinearHeading(new Vector2d(72 - 93, 26 - 72), Math.toRadians(165))
                // 控制点 2 (24, 66)，constant 航向 165°
                .strafeToLinearHeading(new Vector2d(72 - 66, 24 - 72), Math.toRadians(165))
                // 控制点 3 (15, 42)，constant 航向 165°
                .strafeToLinearHeading(new Vector2d(72 - 42, 15 - 72), Math.toRadians(165))
                // 终点 (45, 21) = 第一发射点，航向 165°
                .strafeToLinearHeading(FIRST_SHOOT_POSE.position, FIRST_SHOOT_POSE.heading.toDouble())
                .build();
    }

    /**
     * path3new.pp.json 原路返回：第一发射点 (45,21) → 第二发射点 (36,115)。
     */
    public static Action buildPath3BackToSecondShoot() {
        return builder(LONG_PATH_MAX_VEL)
                // 控制点 3 (15, 42)，航向过渡 ≈ 110°
                .strafeToLinearHeading(new Vector2d(72 - 42, 15 - 72), Math.toRadians(110))
                // 控制点 2 (24, 66)，航向过渡 ≈ 60°
                .strafeToLinearHeading(new Vector2d(72 - 66, 24 - 72), Math.toRadians(60))
                // 控制点 1 (26, 93)，航向过渡 ≈ 20°
                .strafeToLinearHeading(new Vector2d(72 - 93, 26 - 72), Math.toRadians(20))
                // 回到第二发射点，航向 20°
                .strafeToLinearHeading(SECOND_SHOOT_POSE.position, SECOND_SHOOT_POSE.heading.toDouble())
                .build();
    }
}
