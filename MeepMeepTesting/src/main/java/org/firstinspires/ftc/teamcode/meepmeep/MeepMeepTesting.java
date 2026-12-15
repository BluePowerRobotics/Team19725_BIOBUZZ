package org.firstinspires.ftc.teamcode.meepmeep;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.DriveShim;
import com.noahbres.meepmeep.roadrunner.DriveTrainType;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

/**
 * BioBuzz 自动路径离线预演台（MeepMeep 0.1.7 + Road Runner 1.0.1）。
 *
 * <h2>它是什么</h2>
 * MeepMeep 是 Road Runner 官方配套的<b>桌面离线可视化器</b>：不连机器人、不烧 APK，
 * 在电脑上把 {@link TrajectoryActionBuilder} 拼出来的轨迹立刻画在 DECODE 场地图上，
 * 用来看清楚"这条路径最后会画成什么形状、要跑多久"。
 *
 * <h2>和 Dashboard 的关系（重要）</h2>
 * MeepMeep <b>不是</b> dashboard 的插件、也不是 dashboard 的视图，它是独立的 AWT 窗口程序：
 * <ul>
 *   <li>Dashboard（本仓库 {@code dashboard-client/} + {@code dashboard-server/}）：真机在线，
 *       看 Pinpoint 位姿、遥测、Field View 里 {@code Action.preview()} 画的规划路径 —— 跑真车时用；</li>
 *   <li>MeepMeep（本模块）：离线、无机器人，纯几何预演 —— 写路径时用。</li>
 * </ul>
 * 两者并存、互不影响；本模块不参与 APK 打包（root settings.gradle 不 include 它，
 * 用 {@code -p} 单独当独立工程跑）。
 *
 * <h2>怎么跑</h2>
 * <pre>
 *   gradlew -p MeepMeepTesting run
 * </pre>
 * 首次运行会从 maven.brott.dev 下载 MeepMeep-0.1.7.jar（约 14.5 MB，之后走 Gradle 缓存）。
 * 窗口里：底部两条彩条 = 每个车头的动作进度（当前秒数 / 总秒数），拖它们可以倒放/快进。
 *
 * <h2>改哪里</h2>
 * 把 {@link #buildRedAuto}/{@link #buildBlueAuto} 里的路径换成要试的即可。
 * 路径写法与 TeamCode 的 {@code AutoPathTest/PathTestPaths} 完全一致 ——
 * 那边的 {@code line/strafe/spline/turn/combo} 只要把 {@code MecanumDrive::actionBuilder}
 * 换成 {@link DriveShim#actionBuilder(Pose2d)} 就能原样搬过来（本类的 {@code combo} 就是搬运版）。
 *
 * <h2>踩坑记录（0.1.7 实测）</h2>
 * <ol>
 *   <li><b>建完 bot 必须 {@code meepMeep.addEntity(bot)}</b>：{@code DefaultBotBuilder.build()}
 *       只 new 出实体、不注册，漏了这一步<b>车头、轨迹线、底部进度条全都不显示</b>
 *       （只剩转弯指示的小弧线），极易误判成"MeepMeep 不支持 DECODE 场地"。</li>
 *   <li>轨迹线是浅蓝色细线：深色底图（JUICE_DARK + darkMode）上最清楚；浅色底图
 *       （FIELD_DECODE_OFFICIAL + {@code setBackgroundAlpha(0.5f)}）也能看，但更淡。</li>
 *   <li>{@code lineToY()} 之前必须先 {@code setTangent()}，否则 Road Runner 抛
 *       {@code IllegalArgumentException: Path tangent orthogonal to the y-axis}。</li>
 *   <li>屏幕缩放 200% 的机器上窗口会被系统放大 2 倍；{@link #WINDOW_SIZE} 别超过 600。</li>
 * </ol>
 */
public final class MeepMeepTesting {

    /** 起点对齐阈值，与 PathTestPaths.ALIGN_EPS 一致。 */
    private static final double ALIGN_EPS = Math.toRadians(0.5);

    /** 窗口边长（像素）。屏幕缩放 200% 的机器上别超过 600，否则窗口会顶出屏幕。 */
    private static final int WINDOW_SIZE = 560;

    private MeepMeepTesting() {
    }

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(WINDOW_SIZE);

        // ---- 红方：观察区出发，跑 PathTestPaths.combo 的几何 ----
        Pose2d redStart = new Pose2d(-48.0, 48.0, Math.PI / 2);
        RoadRunnerBotEntity red = new DefaultBotBuilder(meepMeep)
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .setDimensions(18, 18)
                .setDriveTrainType(DriveTrainType.MECANUM)
                .setColorScheme(new ColorSchemeRedDark())
                .setStartPose(redStart)
                .build();
        red.runAction(buildRedAuto(red.getDrive(), redStart));
        meepMeep.addEntity(red);

        // ---- 蓝方：同一套几何镜像到下半场，跑 PathTestPaths.spline ----
        Pose2d blueStart = new Pose2d(-48.0, -48.0, -Math.PI / 2);
        RoadRunnerBotEntity blue = new DefaultBotBuilder(meepMeep)
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .setDimensions(18, 18)
                .setDriveTrainType(DriveTrainType.MECANUM)
                .setColorScheme(new ColorSchemeBlueDark())
                .setStartPose(blueStart)
                .build();
        blue.runAction(buildBlueAuto(blue.getDrive(), blueStart));
        meepMeep.addEntity(blue);

        // 深色 DECODE 底图（轨迹线是浅蓝细线，深色底图上最清楚）。
        // 想换浅色：MeepMeep.Background.FIELD_DECODE_OFFICIAL + .setDarkMode(false) + alpha 0.5f
        meepMeep.setBackground(MeepMeep.Background.FIELD_DECODE_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.85f)
                .start();
    }

    /**
     * 红方自动：PathTestPaths.combo 的几何 —— 16 × 16 in 纯平移正方形，
     * 再沿 X 轴来回 20 in 两趟。
     */
    private static com.acmerobotics.roadrunner.Action buildRedAuto(DriveShim drive, Pose2d start) {
        double px = start.position.x;
        return aligned(drive::actionBuilder, start)
                .strafeToConstantHeading(v(start, 16, 0))
                .strafeToConstantHeading(v(start, 16, -16))
                .strafeToConstantHeading(v(start, 0, -16))
                .strafeToConstantHeading(v(start, 0, 0))
                .setTangent(0.0)
                .lineToX(px + 20)
                .setTangent(Math.PI)
                .lineToX(px)
                .setTangent(0.0)
                .lineToX(px + 20)
                .setTangent(Math.PI)
                .lineToX(px)
                .build();
    }

    /** 蓝方自动：PathTestPaths.spline 的几何 —— 菱形五次样条，曲率连续。 */
    private static com.acmerobotics.roadrunner.Action buildBlueAuto(DriveShim drive, Pose2d start) {
        return aligned(drive::actionBuilder, start)
                .splineTo(v(start, 16, -7), -Math.PI / 2)
                .splineToConstantHeading(v(start, 0, -14), -Math.PI)
                .splineToLinearHeading(p(start, -16, -7, -Math.PI), -Math.PI)
                .splineToSplineHeading(p(start, 0, 0, 0), Math.PI / 2)
                .build();
    }

    /**
     * 与 PathTestPaths.aligned 同义：先保证车头朝世界 +X。
     * 起始航向已经对齐时不加 turnTo(0) —— Road Runner 的 constantProfile 要求角度 &gt; 0。
     */
    private static TrajectoryActionBuilder aligned(BuilderFactory factory, Pose2d start) {
        TrajectoryActionBuilder builder = factory.create(start);
        double delta = Math.IEEEremainder(0.0 - start.heading.toDouble(), 2.0 * Math.PI);
        if (Math.abs(delta) > ALIGN_EPS) {
            builder = builder.turnTo(0.0);
        }
        return builder;
    }

    /**
     * 轨迹构建器工厂：TeamCode 侧是 {@code MecanumDrive::actionBuilder}，
     * 桌面侧换成 {@link DriveShim#actionBuilder(Pose2d)}，路径几何一个字都不用改。
     */
    private interface BuilderFactory {
        TrajectoryActionBuilder create(Pose2d beginPose);
    }

    private static Vector2d v(Pose2d start, double lx, double ly) {
        return new Vector2d(start.position.x + lx, start.position.y + ly);
    }

    private static Pose2d p(Pose2d start, double lx, double ly, double headingRad) {
        return new Pose2d(start.position.x + lx, start.position.y + ly, headingRad);
    }
}
