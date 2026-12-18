package org.firstinspires.ftc.teamcode.Auto.AutoAllPath;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;

import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

import java.util.Arrays;

/**
 * 由 {@code Auto/AutoAllPath/path1.pp.json} 与 {@code path3.pp.json} 导出的路径数据。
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

    /** 第二发射点 = path1.pp.json line[1] 终点：(36, 120, -90°) */
    public static final Pose2d SECOND_SHOOT_POSE =
            new Pose2d(72 - 120, 36 - 72, Math.toRadians(-90 + 90));

    /** path1.pp.json 终点 = line[4] 终点：(8.54330709, 96, 0°) */
    public static final Pose2d PATH_END_POSE =
            new Pose2d(72 - 96, 8.54330709 - 72, Math.toRadians(0 + 90));

    /** 第一发射点 = path3.pp.json line[0] 终点：(48, 24, 75°) */
    public static final Pose2d FIRST_SHOOT_POSE =
            new Pose2d(72 - 24, 48 - 72, Math.toRadians(75 + 90));

    /** 每段路径结束后的停顿时间（秒）：让定位收敛、机械结构到位后再走下一段 */
    private static final double SEGMENT_WAIT_SEC = 1.0;

    /** 移动速度上限（in/s）：相对默认 60 降低，使每段移动时间延长约 1.5 秒 */
    private static final double MOVE_VEL_LIMIT = 35.0;

    private PathJsonData() {
    }

    /**
     * 从当前位姿创建 builder。
     *
     * <p>默认速度约束在 drive 构造时固化，因此这里通过每个 {@code strafeToLinearHeading}
     * 的 {@code velOverride} 参数施加 {@link #MOVE_VEL_LIMIT} 的低速约束。
     */
    private static TrajectoryActionBuilder builder() {
        Pose2d start = RobotPosition.getInstance().getPose2d();
        return RobotPosition.getInstance().getDrive()
                .actionBuilder(start, MecanumDrive.PARAMS.maxWheelVel);
    }

    /** 构造低速速度约束（速度上限 {@link #MOVE_VEL_LIMIT}，角速度保持默认）。 */
    private static VelConstraint slowVelConstraint() {
        MecanumDrive drive = RobotPosition.getInstance().getDrive();
        return new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MOVE_VEL_LIMIT),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel)));
    }

    // =====================================================================
    // path1.pp.json 各段
    // =====================================================================

    /**
     * path1.pp.json line[0] + line[1]：起点 → 第二发射点 (36, 120)。
     *
     * <pre>
     *   line[0]: control(48,30) → control(36,35) → end(13.11,48)   heading 90°→180°
     *   line[1]: Pen Stroke end(36,120)                            heading 180°→-90°
     * </pre>
     */
    public static Action buildPathToSecondShoot() {
        return builder()
                // 控制点 1 (48, 30)，航向取 90°→180° 中点的转换值 ≈ -135°
                .strafeToLinearHeading(new Vector2d(72 - 30, 48 - 72), Math.toRadians(-135), slowVelConstraint())
                // 控制点 2 (36, 35)，航向过渡 ≈ -110°
                .strafeToLinearHeading(new Vector2d(72 - 35, 36 - 72), Math.toRadians(-110), slowVelConstraint())
                // line[0] 终点 (13.11, 48)，航向 180°→270°（即 -90°）
                .strafeToLinearHeading(new Vector2d(72 - 48, 13.11 - 72), Math.toRadians(-90), slowVelConstraint())
                // line[1] 终点 (36, 120) = 第二发射点，航向 -90°→0°
                .strafeToLinearHeading(SECOND_SHOOT_POSE.position, SECOND_SHOOT_POSE.heading.toDouble(), slowVelConstraint())
                .waitSeconds(SEGMENT_WAIT_SEC)
                .build();
    }

    /**
     * path1.pp.json line[2] + line[3]：第二发射点 → line[3] 终点 (48,120)。
     *
     * <pre>
     *   line[2]: (36,120) → (48,130.89)   constant 90°（reverse，忽略）
     *   line[3]: (48,130.89) → (48,120)   linear 90°→-70°
     * </pre>
     */
    public static Action buildPathContinue() {
        return builder()
                // line[2] 终点 (48, 130.89)，航向 90°→180°
                .strafeToLinearHeading(new Vector2d(72 - 130.88897638, 48 - 72), Math.toRadians(180), slowVelConstraint())
                // line[3] 终点 (48, 120)，航向 180°→0°
                .strafeToLinearHeading(new Vector2d(72 - 120, 48 - 72), Math.toRadians(0), slowVelConstraint())
                .waitSeconds(SEGMENT_WAIT_SEC)
                .build();
    }

    /**
     * path1.pp.json line[4]：停靠段（最后一段）。
     *
     * <pre>
     *   line[4]: (48,120) → (8.54,96)   constant 0°（reverse，忽略），控制点 (34,106)、(24,96)
     * </pre>
     *
     * <p>终点即 {@link #PATH_END_POSE}（path1.pp.json 的最终停靠位姿）。
     */
    public static Action buildPathParking() {
        return builder()
                // 控制点 1 (34, 106) 作折线必经点，航向过渡 ≈ 45°
                .strafeToLinearHeading(new Vector2d(72 - 106, 34 - 72), Math.toRadians(45), slowVelConstraint())
                // 控制点 2 (24, 96) 作折线必经点，航向过渡 ≈ 70°
                .strafeToLinearHeading(new Vector2d(72 - 96, 24 - 72), Math.toRadians(70), slowVelConstraint())
                // line[4] 终点 (8.54, 96)，航向 0°→90°
                .strafeToLinearHeading(PATH_END_POSE.position, PATH_END_POSE.heading.toDouble(), slowVelConstraint())
                .waitSeconds(SEGMENT_WAIT_SEC)
                .build();
    }

    // =====================================================================
    // path3.pp.json（第二发射点 ↔ 第一发射点，往返）
    // =====================================================================

    /**
     * path3.pp.json line[0]：第二发射点 (45,120) → 第一发射点 (48,24)。
     *
     * <pre>
     *   control (20,96) → control (12,72) → control (20,44) → end (48,24)   constant 75°
     * </pre>
     */
    public static Action buildPath3ToFirstShoot() {
        return builder()
                // 控制点 1 (20, 96)，constant 航向 165°
                .strafeToLinearHeading(new Vector2d(72 - 96, 20 - 72), Math.toRadians(165), slowVelConstraint())
                // 控制点 2 (12, 72)，constant 航向 165°
                .strafeToLinearHeading(new Vector2d(72 - 72, 12 - 72), Math.toRadians(165), slowVelConstraint())
                // 控制点 3 (20, 44)，constant 航向 165°
                .strafeToLinearHeading(new Vector2d(72 - 44, 20 - 72), Math.toRadians(165), slowVelConstraint())
                // 终点 (48, 24) = 第一发射点，航向 165°
                .strafeToLinearHeading(FIRST_SHOOT_POSE.position, FIRST_SHOOT_POSE.heading.toDouble(), slowVelConstraint())
                .waitSeconds(SEGMENT_WAIT_SEC)
                .build();
    }

    /**
     * path3.pp.json 原路返回：第一发射点 (48,24) → 第二发射点 (36,120)。
     */
    public static Action buildPath3BackToSecondShoot() {
        return builder()
                // 控制点 3 (20, 44)，航向过渡 ≈ 110°
                .strafeToLinearHeading(new Vector2d(72 - 44, 20 - 72), Math.toRadians(110), slowVelConstraint())
                // 控制点 2 (12, 72)，航向过渡 ≈ 55°
                .strafeToLinearHeading(new Vector2d(72 - 72, 12 - 72), Math.toRadians(55), slowVelConstraint())
                // 控制点 1 (20, 96)，航向过渡 ≈ 0°
                .strafeToLinearHeading(new Vector2d(72 - 96, 20 - 72), Math.toRadians(0), slowVelConstraint())
                // 回到第二发射点，航向 0°
                .strafeToLinearHeading(SECOND_SHOOT_POSE.position, SECOND_SHOOT_POSE.heading.toDouble(), slowVelConstraint())
                .waitSeconds(SEGMENT_WAIT_SEC)
                .build();
    }
}
