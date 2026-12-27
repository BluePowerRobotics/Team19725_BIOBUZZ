package org.firstinspires.ftc.teamcode.Processors.VisionLocalizer;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.RoadRunner.Localizer;

import java.util.List;

/**
 * 基于 Limelight MegaTag1 的视觉定位器。
 *
 * <p>每帧调用 {@link #update()} 从 Limelight 拉取最新结果后:
 * <ul>
 *   <li>{@link #getPose()}    修正后的全局位姿 (英寸, 英寸, 弧度)</li>
 *   <li>{@link #getRawPose()} 未修正的原始位姿 (对比调试用)</li>
 *   <li>{@link #getHiveAngle()} / {@link #getHiveState()} / {@link #isHiveEstimated()} HIVE 倾角观测</li>
 *   <li>{@link #getAmbiguity()} / {@link #getStdDevs()} 质量指标 (供 EKF 自适应 R)</li>
 * </ul>
 *
 * <p><b>HIVE 解算</b> (实现见 MT1Localizer.md §三, 推导见 OneMap_MT1Localizer.md):
 * Limelight 中加载的是 HIVE <b>水平参考状态</b> 的地图, 而实际 HIVE 绕枢轴
 * (过 (0,0,h), 方向沿 y 轴) 旋转了 θ, 因此 botpose 与真实位姿相差一个绕 y 轴的旋转:
 * {@code T' = T_rot(φ)·T}, 其中 {@code φ = -θ}。利用机器人贴地约束 (z ≈ 0) 解出 φ,
 * 再复原真实位姿并得到倾角观测 θ = -φ。
 *
 * <p><b>队伍颜色</b>: 构造时按 {@link TeamColor} 切换 Limelight pipeline
 * (红方 0 / 蓝方 1), 以加载本方 HIVE 的场地地图; 不传颜色时默认红方。
 *
 * <p><b>本类只输出逐帧观测</b> (倾角与瞬时状态), 不做时间滤波、不做状态保持 ——
 * 连续估计 (滤波 / 滞回 / 保持上一次状态) 由 RobotPosition 等外部模块负责。
 *
 * <p><b>不再有 EKF 更新拒绝</b>: 原先按「HIVE 读数为 MIDDLE」或「扫到对侧 TAG」把该帧
 * 标记为不可信并要求上层跳过融合。该门控在复位阶段会把所有帧判成不可信
 * （复位时 HIVE 往往正好处在水平或刚抬起的中间态）, 导致视觉均值校准采不到样本、
 * 复位退回默认位姿。现已移除该门控: 融合定位器不再因 MIDDLE / 对侧 TAG 而拒绝位姿,
 * 只保留 {@link #isValid()} 与 {@link #isHiveEstimated()} 两个有效性判据;
 * 位姿跳变由融合定位器自身的绝对新息门控负责剔除。
 * {@link #getHiveAngle()} / {@link #getHiveState()} 的输出不受影响。
 */
//limelight offset: front 0.2267 up 0.2072 right 0 pitch 45
@Config
public class MT1Localizer implements Localizer {

    /** HIVE 抬升状态: 逐帧瞬时分类, 不含滞回 (MT1Localizer.md §3.4) */
    public enum HiveState {
        /** 倾角足够小 (|θ| ≤ hiveCellDownAngleDeg), HIVE 视为水平/中间 */
        MIDDLE,
        /** AUDIENCE_UP 侧抬升 */
        AUDIENCE_UP,
        /** AUDIENCE_DOWN 侧抬升 */
        AUDIENCE_DOWN,
        /** 本帧无有效观测 (无标签 / 无解 / 姿态交叉校验失败 / 倾角被拒) */
        UNKNOWN
    }

    private final Limelight3A limelight;

    /** 队伍颜色: 决定 pipeline, 也决定"对侧 TAG"的归属区间 */
    private final TeamColor teamColor;

    /** 单位转换: 1 m = 39.3701 in */
    private static final double M_TO_INCH = 39.37007874;

    /** 红方使用的 Limelight pipeline 索引 */
    private static final int PIPELINE_RED = 0;
    /** 蓝方使用的 Limelight pipeline 索引 */
    private static final int PIPELINE_BLUE = 1;
    /**
     * stdDev 非有限/非法时的兜底值 {x, y, z, roll, pitch, yaw} (米/度):
     * x/y/z 取 1 m、角度取 30°, 属高不确定度, 下游 R 会被放大而非误信。
     */
    private static final double[] STD_DEV_FALLBACK = {1.0, 1.0, 1.0, 30.0, 30.0, 30.0};

    // ---- 最新结果缓存 ----
    private LLResult latestResult;
    private Pose3D botpose;
    private boolean valid;

    // ---- MegaTag1 质量指标 ----
    /** MT1 标准偏差 [x, y, z, roll, pitch, yaw] (米/度) */
    private double[] stdDevs;
    /** 用于解算的标签数量 */
    private int tagCount;
    /** 标签平均距离 (米) */
    private double avgDist;
    /** 标签平均面积 */
    private double avgArea;
    /** 标签跨度 (米) */
    private double span;
    /** 位姿时间戳 (秒) */
    private double timestamp;
    /** 捕获延迟 (毫秒, 见 SDK LLResult.getCaptureLatency 文档) */
    private double captureLatency;
    /**
     * 该帧捕获时刻的时间戳 (秒), 已换算到 {@link System#nanoTime()} 基准。
     * Limelight 硬件时间戳与 System.nanoTime() 分属不同时钟, 不可直接相减/比较;
     * 此值与 EKF/UKF 内 predict 快照同基准, 供视觉时间戳回滚重放使用。
     *
     * <p>仅在检测到新物理帧时刷新: 同一物理帧被重复读取时保持恒定, 否则每次读取都会产生
     * 一个递增的估计值, 使滤波器基于时间戳的过时观测去重 (lastUpdateTime) 失效, 导致同一
     * 观测被重复融合。
     */
    private double timestampNano;

    /**
     * 上一物理帧的 Limelight 硬件时间戳 (秒), 用于判定本帧是否为新帧。
     * 初始为 NaN (与任何取值都不相等), 保证首帧被判定为新帧。
     */
    private double lastFrameTimestamp = Double.NaN;

    // ---- 单标签最大倾斜度 (越大越模糊) ----
    private double maxFiducialSkew;

    // ---- 原始位姿 (未修正, 英寸/弧度) ----
    private double rawXIn;
    private double rawYIn;
    private double rawZIn;
    private double rawYaw;
    private double rawPitch;
    private double rawRoll;

    // ---- HIVE 解算观测 (逐帧, 无滤波/无状态保持) ----
    /** HIVE 倾角观测 θ = -φ (弧度), 未解出时为 NaN */
    private double hiveAngle = Double.NaN;
    /** 本帧 HIVE 倾角观测的瞬时状态 */
    private HiveState hiveState = HiveState.UNKNOWN;
    /** 本帧是否成功解出倾角观测 */
    private boolean hiveEstimated = false;
    /** 本帧识别到的 fiducial ID（用于对侧 TAG 判定） */
    private int[] observedTagIds = new int[0];
    /** 修正后的真实位姿 (英寸, 英寸, 弧度) */
    private double correctedXIn;
    private double correctedYIn;
    private double correctedYaw;
    /**
     * 姿态交叉校验偏差 (度): 用位置通路选出的 φ 对 raw 姿态做逆旋转 (R_true = Ry(-φ)·R') 后,
     * 机器人残余倾斜角 (pitch + roll 合成)。残差超过容差说明候选 φ 与姿态不符
     * (z' 退化帧或取到错误根), 该帧被拒绝。无观测时为 NaN。
     */
    private double pitchCheckErrDeg = Double.NaN;

    // ==================== 构造 ====================

    /**
     * 默认按红方初始化 (pipeline 0)。
     *
     * @param limelight 已初始化并调用过 {@link Limelight3A#start()} 的 Limelight3A 实例
     */
    public MT1Localizer(Limelight3A limelight) {
        this(limelight, TeamColor.RED);
    }

    /**
     * @param limelight 已初始化并调用过 {@link Limelight3A#start()} 的 Limelight3A 实例
     * @param teamColor 队伍颜色: {@link TeamColor#RED} 加载 pipeline 0, {@link TeamColor#BLUE} 加载 pipeline 1
     */
    public MT1Localizer(Limelight3A limelight, TeamColor teamColor) {
        this.limelight = limelight;
        this.teamColor = teamColor;
        this.valid = false;
        this.stdDevs = new double[6];
        // 按队伍颜色切换 pipeline (红 0 / 蓝 1), 决定加载哪一方 HIVE 的场地地图
        limelight.pipelineSwitch(teamColor == TeamColor.BLUE ? PIPELINE_BLUE : PIPELINE_RED);
    }

    // ==================== 核心更新 ====================

    /**
     * 从 Limelight 拉取最新 MegaTag1 结果, 并解算 HIVE 倾角观测与修正位姿。
     * 应在每帧循环中调用。
     *
     * @return 零速度（视觉定位器无法提供速度）
     */
    @Override
    public PoseVelocity2d update() {
        latestResult = limelight.getLatestResult();

        if (latestResult == null || !latestResult.isValid()) {
            valid = false;
            resetHiveObservation();
            return new PoseVelocity2d(new Vector2d(0, 0), 0);
        }

        botpose = latestResult.getBotpose();
        if (botpose == null) {
            valid = false;
            resetHiveObservation();
            return new PoseVelocity2d(new Vector2d(0, 0), 0);
        }

        // 提取 MegaTag1 质量指标
        // 固件可能返回 null 或长度不足的数组, 直接覆盖会让 getStdDevs()/adaptR() 抛 NPE/越界。
        // 保留上一次有效值 (避免整组置 0 被误判为高置信度), 保证 stdDevs 恒为非空且长度 6。
        double[] mt1StdDevs = latestResult.getStddevMt1();
        if (mt1StdDevs != null && mt1StdDevs.length >= stdDevs.length) {
            // 固件偶发返回 NaN/Inf (如无质量估计时输出 nan JSON):
            // 复制一份并逐项清洗, 非有限值用保守上界替代, 避免下游 adaptR 生成 NaN 的 R
            double[] cleaned = mt1StdDevs.clone();
            for (int i = 0; i < stdDevs.length; i++) {
                if (!Double.isFinite(cleaned[i]) || cleaned[i] < 0) {
                    cleaned[i] = STD_DEV_FALLBACK[i];
                }
            }
            stdDevs = cleaned;
        }
        tagCount = latestResult.getBotposeTagCount();
        avgDist = latestResult.getBotposeAvgDist();
        avgArea = latestResult.getBotposeAvgArea();
        span = latestResult.getBotposeSpan();
        double frameTimestamp = latestResult.getTimestamp();
        // 判定是否为新物理帧: Limelight 帧率低于循环频率时 getLatestResult() 会重复返回同一帧,
        // 其硬件时间戳恒定。仅当硬件时间戳变化时才视为新帧。
        boolean isNewFrame = frameTimestamp != lastFrameTimestamp;
        lastFrameTimestamp = frameTimestamp;
        timestamp = frameTimestamp;

        captureLatency = latestResult.getCaptureLatency();
        // 换算到 System.nanoTime() 基准: 以本地收到结果的时刻减去捕获延迟, 估计该帧的捕获时刻。
        // (Limelight 硬件时间戳与 System.nanoTime() 分属不同时钟, 不可直接比较)
        // 仅新帧才刷新 timestampNano: 重复读取同一帧时保持时间戳恒定, 使 EKF/UKF 的
        // lastUpdateTime 去重与 ReplayBuffer 回滚重放不会被同一物理帧重复触发。
        if (isNewFrame) {
            timestampNano = System.nanoTime() / 1e9 - captureLatency / 1000.0;
        }

        // 计算单标签最大倾斜度 (skew 越大 → 姿态解算越模糊), 同时缓存本帧 TAG ID
        maxFiducialSkew = 0.0;
        List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
        if (fiducials != null) {
            int[] ids = new int[fiducials.size()];
            int n = 0;
            for (LLResultTypes.FiducialResult fr : fiducials) {
                double skew = fr.getSkew();
                if (skew > maxFiducialSkew) {
                    maxFiducialSkew = skew;
                }
                ids[n++] = fr.getFiducialId();
            }
            observedTagIds = ids;
        } else {
            observedTagIds = new int[0];
        }

        // 原始位姿: 米 → 英寸, 度 → 弧度
        rawXIn = botpose.getPosition().x * M_TO_INCH;
        rawYIn = botpose.getPosition().y * M_TO_INCH;
        rawZIn = botpose.getPosition().z * M_TO_INCH;
        rawYaw = botpose.getOrientation().getYaw(AngleUnit.RADIANS);
        rawPitch = botpose.getOrientation().getPitch(AngleUnit.RADIANS);
        rawRoll = botpose.getOrientation().getRoll(AngleUnit.RADIANS);

        // 位姿非有限 (NaN/Inf) 视为本帧无效, 不输出给下游
        if (!Double.isFinite(rawXIn) || !Double.isFinite(rawYIn) || !Double.isFinite(rawZIn)
                || !Double.isFinite(rawYaw) || !Double.isFinite(rawPitch)
                || !Double.isFinite(rawRoll)) {
            valid = false;
            resetHiveObservation();
            return new PoseVelocity2d(new Vector2d(0, 0), 0);
        }

        valid = true;

        // 单地图 HIVE 解算: 输出倾角观测并得到修正后的真实位姿
        solveHiveObservation();

        return new PoseVelocity2d(new Vector2d(0, 0), 0);
    }

    // ==================== HIVE 解算 (MT1Localizer.md §三) ====================

    /**
     * 解算本帧的 HIVE 倾角观测与修正位姿 (MT1Localizer.md §3.2 ~ §3.4)。
     *
     * <p>解算失败 (无解 / 姿态交叉校验失败 / 解算参数非法) 时 {@link #isHiveEstimated()} 为 false,
     * 此时 {@link #getPose()} 回退为未修正的原始位姿。
     */
    private void solveHiveObservation() {
        resetHiveObservation();

        final double h = HypParams.hivePivotHeightIn;
        if (!(h > 0)) {
            // 枢轴高度未标定: 不解算, 避免输出无意义的倾角观测
            return;
        }

        // ---- §3.2 贴地约束: A·sinφ + B·cosφ = C ----
        final double a = rawXIn;
        final double b = rawZIn - h;
        final double c = -h;
        final double radius = Math.hypot(a, b);

        // 可解性检查: |C| > R 时该帧无解
        if (radius < 1e-9 || Math.abs(c) > radius) {
            return;
        }

        // ---- 姿态约束参数: 由 raw yaw/pitch/roll 重建 R' (SDK 约定: 内旋 yaw → pitch → roll) ----
        // 机器人贴地时真实姿态只剩 yaw, 故 R_true = Ry(-φ)·R' 的第三行应为 (0,0,1)。
        // 该约束同时用 pitch 与 roll 两个分量, 航向 ±90° 时也不会像单看 pitch 那样失去判别力,
        // 并用于在位置通路的两个候选根中挑选物理解 (避免取错根)。
        final double cy = Math.cos(rawYaw);
        final double sy = Math.sin(rawYaw);
        final double cp = Math.cos(rawPitch);
        final double sp = Math.sin(rawPitch);
        final double cr = Math.cos(rawRoll);
        final double sr = Math.sin(rawRoll);
        final double r00 = cy * cp;
        final double r01 = cy * sp * sr - sy * cr;
        final double r10 = sy * cp;
        final double r20 = -sp;
        final double r21 = cp * sr;

        // ---- 候选根 + 姿态交叉校验 ----
        // 位置通路 (z' 贴地约束) 可能给出两个都落在窗口内的根, 其中较小 |φ| 未必是物理解;
        // 用姿态残差对每个候选根评估并取残差最小者, 再按容差判退化帧。
        final double[] candidates = solvePhiCandidates(a, b, c,
                Math.toRadians(HypParams.hiveCellUpAngleDeg));
        double phi = Double.NaN;
        double bestResidualDeg = Double.POSITIVE_INFINITY;
        for (double candidate : candidates) {
            double residualDeg = flatAttitudeResidualDeg(candidate, r00, r01, r20, r21);
            if (residualDeg < bestResidualDeg) {
                bestResidualDeg = residualDeg;
                phi = candidate;
            }
        }
        if (Double.isNaN(phi)) {
            return;
        }
        pitchCheckErrDeg = bestResidualDeg;
        // 用 !(<=) 而非 >: NaN 时 > 为 false 会误通过校验
        if (!(pitchCheckErrDeg <= HypParams.hivePitchCheckTolDeg)) {
            return;
        }

        // ---- §3.3 位置修正 ----
        final double cosPhi = Math.cos(phi);
        final double sinPhi = Math.sin(phi);
        correctedXIn = a * cosPhi - rawZIn * sinPhi + h * sinPhi;
        correctedYIn = rawYIn;

        // ---- §3.3 姿态修正: R = Ry(-φ)·R', yaw = atan2(R10, R00) ----
        // R' 的第一列即机器人 x 轴在场坐标系下的方向
        correctedYaw = Math.atan2(r10, cosPhi * r00 - sinPhi * r20);

        // 修正结果非有限则整帧判为解算失败, 不输出 hiveEstimated
        if (!Double.isFinite(correctedXIn) || !Double.isFinite(correctedYIn)
                || !Double.isFinite(correctedYaw)) {
            return;
        }

        // ---- §3.1 / §3.4 倾角观测与瞬时状态 ----
        hiveAngle = -phi;                       // θ = -φ
        hiveState = classifyHive(hiveAngle);
        hiveEstimated = true;
    }

    /**
     * 解三角方程 A·sinφ + B·cosφ = C, 返回所有落在 ±maxTilt 窗口内的候选根 (MT1Localizer.md §3.2-2)。
     *
     * <p>两族解为 α - atan2(B,A) 与 π - α - atan2(B,A) (α = asin(C/R))。
     * 两族可能同时落入窗口, 且较小 |φ| 不一定是物理解, 因此这里不直接取根,
     * 而交给 {@link #flatAttitudeResidualDeg} 按姿态残差挑选。
     *
     * @param a       A = x' (英寸)
     * @param b       B = z' - h (英寸)
     * @param c       C = -h (英寸)
     * @param maxTilt 取根筛选用的最大倾角 (弧度)
     * @return 候选 φ 数组 (弧度), 无解时为空数组
     */
    private static double[] solvePhiCandidates(double a, double b, double c, double maxTilt) {
        final double radius = Math.hypot(a, b);
        final double base = Math.atan2(b, a);
        final double alpha = Math.asin(Math.max(-1.0, Math.min(1.0, c / radius)));

        final double phi1 = normalize(alpha - base);
        final double phi2 = normalize(Math.PI - alpha - base);

        final boolean in1 = Math.abs(phi1) <= maxTilt;
        final boolean in2 = Math.abs(phi2) <= maxTilt;
        if (in1 && in2) {
            if (Math.abs(phi1 - phi2) < 1e-9) {
                return new double[]{phi1};
            }
            return new double[]{phi1, phi2};
        }
        if (in1) {
            return new double[]{phi1};
        }
        if (in2) {
            return new double[]{phi2};
        }
        return new double[0];
    }

    /**
     * 姿态交叉校验残差 (度): 候选 φ 对应的 R_true = Ry(-φ)·R' 的第三行与 (0,0,1) 的夹角。
     *
     * <p>机器人贴地时真实 pitch = roll = 0, 故正确的 φ 应使 R_true 仅剩绕 z 轴的 yaw;
     * 残差为 0。使用第三行的 x/y 两个分量 (pitch + roll) 可覆盖任意航向
     * (仅用 pitch 时, 航向 ±90° 附近残差恒为 0, 无法区分候选根)。
     *
     * @param phi 候选 φ (弧度)
     * @param r00 R'[0][0]
     * @param r01 R'[0][1]
     * @param r20 R'[2][0]
     * @param r21 R'[2][1]
     * @return 夹角残差 (度, [0, 90])
     */
    private static double flatAttitudeResidualDeg(double phi,
                                                  double r00, double r01, double r20, double r21) {
        final double sinPhi = Math.sin(phi);
        final double cosPhi = Math.cos(phi);
        // Ry(-φ) 的第三行为 [sinφ, 0, cosφ], 与 R' 相乘得 R_true 第三行前两列
        final double r20True = sinPhi * r00 + cosPhi * r20;
        final double r21True = sinPhi * r01 + cosPhi * r21;
        final double sinTilt = Math.hypot(r20True, r21True);
        return Math.toDegrees(Math.asin(Math.min(1.0, sinTilt)));
    }

    /**
     * 逐帧瞬时分类 (MT1Localizer.md §3.4), <b>不含滞回</b>:
     * <ul>
     *   <li>|θ| ≤ hiveCellDownAngleDeg → {@link HiveState#MIDDLE}</li>
     *   <li>hiveCellDownAngleDeg &lt; |θ| &lt; hiveCellUpAngleDeg → HIVE 稳定位于一侧,
     *       按 θ 正负判定 {@link HiveState#AUDIENCE_UP} / {@link HiveState#AUDIENCE_DOWN}</li>
     * </ul>
     * |θ| ≥ hiveCellUpAngleDeg 的帧已在 {@link #solvePhiCandidates} 取根时被拒绝, 不会进入本方法。
     */
    private static HiveState classifyHive(double theta) {
        if (Math.abs(theta) <= Math.toRadians(HypParams.hiveCellDownAngleDeg)) {
            return HiveState.MIDDLE;
        }
        final boolean up = HypParams.hivePositiveAngleIsAudienceUp == (theta > 0);
        return up ? HiveState.AUDIENCE_UP : HiveState.AUDIENCE_DOWN;
    }

    /** 角度归一化到 [-π, π)。 */
    private static double normalize(double angle) {
        double result = (angle + Math.PI) % (2 * Math.PI);
        if (result < 0) {
            result += 2 * Math.PI;
        }
        return result - Math.PI;
    }

    /** 清空本帧 HIVE 观测 (无效帧或解算失败时调用)。 */
    private void resetHiveObservation() {
        hiveEstimated = false;
        hiveAngle = Double.NaN;
        hiveState = HiveState.UNKNOWN;
        pitchCheckErrDeg = Double.NaN;
    }

    // ==================== 位姿输出 (Localizer 接口) ====================

    /**
     * @return HIVE 解算成功时为修正后的真实位姿, 否则回退为未修正的原始位姿
     *         (英寸, 英寸, 弧度); 无有效结果时为 (0,0,0)。
     *         坐标系: FTC 标准场地坐标系, 原点为场地中心
     */
    @Override
    public Pose2d getPose() {
        if (!valid || botpose == null) {
            return new Pose2d(0, 0, 0);
        }
        if (hiveEstimated) {
            return new Pose2d(correctedXIn, correctedYIn, correctedYaw);
        }
        return getRawPose();
    }

    /** 视觉定位器不支持设置位姿。 */
    @Override
    public void setPose(Pose2d pose) {
        // no-op
    }

    /**
     * @return 未经 HIVE 修正的原始位姿 (英寸, 英寸, 弧度), 供与修正位姿对比
     */
    public Pose2d getRawPose() {
        if (!valid || botpose == null) {
            return new Pose2d(0, 0, 0);
        }
        return new Pose2d(rawXIn, rawYIn, rawYaw);
    }

    /**
     * @return 原始位姿的高度 z (英寸)。
     *
     * <p><b>z 是倾角信息的位置通路载体</b>: 由解算模型 F(φ) = x'·sinφ + (z'-h)·cosφ + h,
     * 恒有 F(0) = z'。因此 |z'| ≈ 0 时位置通路解出的 φ 必然退化到 0 (θ = 0),
     * 与 HIVE 的真实倾角无关。此类帧由 {@link #getHivePitchCheckErrDeg()} 的姿态通路交叉校验识别并丢弃。
     * 若 HIVE 已明显倾斜而本值持续 ≈ 0, 说明当前加载的 fmap 未包含本方 HIVE 的
     * <b>水平参考态</b>标签 (或位姿来自场地上其他固定标签), 属于配置问题而非算法问题 (调试用)。
     */
    public double getRawZIn() {
        return rawZIn;
    }

    /**
     * @return 原始位姿的 pitch (弧度, 未经修正)。
     *         地图被 HIVE 带动旋转时 pitch 会随之明显变化, 可作为倾角的旁证
     *         (θ = 30° 且地图为水平参考态时, 本值约为 ±30°·cos(航向))。
     */
    public double getRawPitch() {
        return rawPitch;
    }

    /**
     * @return 本帧识别到的所有 fiducial ID, 逗号分隔。
     *         调试用: 确认只包含本方 HIVE 的标签 (混入固定场地标签会稀释倾角信息)
     */
    public String getTagIds() {
        if (latestResult == null) {
            return "";
        }
        List<LLResultTypes.FiducialResult> fiducials = latestResult.getFiducialResults();
        if (fiducials == null) {
            return "";
        }
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult fr : fiducials) {
            if (ids.length() > 0) {
                ids.append(',');
            }
            ids.append(fr.getFiducialId());
        }
        return ids.toString();
    }

    /** @return 当前输出位姿的数组形式 {x, y, theta} (英寸, 英寸, 弧度) */
    public double[] getPoseArray() {
        Pose2d pose = getPose();
        return new double[]{pose.position.x, pose.position.y, pose.heading.toDouble()};
    }

    /**
     * @return 原始 Pose3D 对象，包含完整的 6DOF 位姿
     */
    public Pose3D getBotpose() {
        return botpose;
    }

    /**
     * @return 位姿的标准偏差 {@code double[6] = {x, y, z, roll, pitch, yaw}} (米/度)
     */
    public double[] getStdDevs() {
        // 返回副本, 避免调用方直接改写内部状态
        return stdDevs.clone();
    }

    // ==================== HIVE 观测输出 ====================

    /**
     * @return HIVE 倾角观测 θ = -φ (弧度); 未解出时为 {@link Double#NaN}
     */
    public double getHiveAngle() {
        return hiveAngle;
    }

    /**
     * @return 本帧 HIVE 倾角的瞬时状态 (无滞回); 无有效观测时为 {@link HiveState#UNKNOWN}
     */
    public HiveState getHiveState() {
        return hiveState;
    }

    /**
     * @return 本帧是否成功解出 HIVE 倾角观测。
     *         外部据此区分"确实水平 (MIDDLE)"与"没看见 / 不可解 (UNKNOWN)"。
     */
    public boolean isHiveEstimated() {
        return hiveEstimated;
    }

    /**
     * @return 姿态交叉校验残差 (度): 选出的 φ 对 raw 姿态逆旋转后机器人的残余倾斜角
     *         (pitch + roll 合成, 正确时应为 0)。该值超过 {@link HypParams#hivePitchCheckTolDeg}
     *         的帧被视为 z' 退化帧/取根不符并丢弃, 因此本值只在 {@link #isHiveEstimated()}
     *         为 true 时 ≤ 容差。无观测时为 {@link Double#NaN}
     */
    public double getHivePitchCheckErrDeg() {
        return pitchCheckErrDeg;
    }

    // ==================== 不确定度 ====================

    /**
     * 综合不确定度指标。
     * 基于 MT1 标准偏差计算的平面位置不确定度 (米)。
     * 值越小 = 定位越可靠。
     *
     * <p>计算公式: sqrt(stdX^2 + stdY^2)
     * <p>典型阈值参考:
     * <ul>
     *   <li>&lt; 0.05  → 高置信度</li>
     *   <li>0.05~0.15 → 中等置信度</li>
     *   <li>&gt; 0.15  → 低置信度，建议丢弃</li>
     * </ul>
     *
     * @return 平面位置不确定度 (米)
     */
    public double getAmbiguity() {
        if (!valid || stdDevs == null || stdDevs.length < 2) {
            return Double.MAX_VALUE;
        }
        return Math.sqrt(stdDevs[0] * stdDevs[0] + stdDevs[1] * stdDevs[1]);
    }

    /**
     * 角度不确定度 (弧度)。
     * 基于 MT1 标准偏差的 yaw 分量。
     *
     * @return yaw 不确定度 (弧度)
     */
    public double getAngularAmbiguity() {
        if (!valid || stdDevs == null || stdDevs.length < 6) {
            return Double.MAX_VALUE;
        }
        return Math.toRadians(stdDevs[5]);
    }

    // ==================== 质量指标 ====================

    /** @return 解算使用的 AprilTag 数量 */
    public int getTagCount() {
        return tagCount;
    }

    /** @return 标签平均距离 (米) */
    public double getAvgDist() {
        return avgDist;
    }

    /** @return 标签平均面积 */
    public double getAvgArea() {
        return avgArea;
    }

    /** @return 标签跨度 (米) */
    public double getSpan() {
        return span;
    }

    /** @return 单标签最大倾斜度 (与姿态模糊相关) */
    public double getMaxFiducialSkew() {
        return maxFiducialSkew;
    }

    /** @return 位姿时间戳 (秒), 与 {@link System#nanoTime()} 不同基准 */
    public double getTimestamp() {
        return timestamp;
    }

    /** @return 捕获延迟 (毫秒) */
    public double getCaptureLatency() {
        return captureLatency;
    }

    /**
     * @return 该帧捕获时刻的时间戳 (秒), 已换算到 {@link System#nanoTime()} 基准,
     *         与 EKF/UKF 内 predict 快照同基准, 供视觉时间戳回滚重放使用
     */
    public double getTimestampNanoBase() {
        return timestampNano;
    }

    /** @return 当前是否有有效定位结果 */
    public boolean isValid() {
        return valid;
    }

    // ==================== 便捷判断 ====================

    /**
     * 判断当前定位是否足够可靠 (用于 EKF 更新门控)。
     * 综合条件: 有效 + 标签数>=2 + 不确定度<阈值。
     *
     * @param ambiguityThreshold 不确定度阈值 (米)
     * @return true 如果定位可靠
     */
    public boolean isReliable(double ambiguityThreshold) {
        return valid && tagCount >= 2 && getAmbiguity() < ambiguityThreshold;
    }
}
