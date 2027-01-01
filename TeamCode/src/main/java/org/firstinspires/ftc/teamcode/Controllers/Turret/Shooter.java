package org.firstinspires.ftc.teamcode.Controllers.Turret;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utility.AimGeometry;
import org.firstinspires.ftc.teamcode.utility.Shooter.FlywheelCalculator;
import org.firstinspires.ftc.teamcode.utility.Shooter.FlywheelDropParams;
import org.firstinspires.ftc.teamcode.utility.Shooter.FlywheelParams;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

/**
 * 单个发射器控制器：飞轮速度闭环 + 扳机舵机（固定仰角结构，无俯仰舵机）。
 *
 * <p><b>两个发射器共用一套控制律、各用一套参数</b>：实机是一个大球飞轮 + 一个小球飞轮，
 * 二者惯量、齿比、静摩擦都不同。所以飞轮参数不是静态裸字段，而是
 * {@link Params#flywheel}（类型 {@link FlywheelParams}）——大球持
 * {@code FlywheelParams.BIG}、小球持 {@code FlywheelParams.SMALL}，
 * 两套参数在 Dashboard 上独立可见、独立整定。
 *
 * <p><b>飞轮基线控制律与 {@code Controllers.Shooter.PrototypeShooter} 一致</b>（第 4 代，2026-10-22）：
 * <pre>
 *   duty = s·(kS·sgn(ω*) + kff·ω*) + kp·(ω*-ωf) + ki·∫(ω*-ωf)
 * </pre>
 * 现行默认（第五代：小飞轮独立，2026-12-18 定稿）：大飞轮保持第 4 代基线；小飞轮在基线上
 * 独立启用掉速应对状态机（默认 {@code MODE2_LOCK_DUTY}）；自适应 PI 暂不启用。
 * 计算逻辑全部在 {@link FlywheelCalculator}（{@code utility/Shooter}）里，本类每帧
 * {@code params.flywheel.applyTo(calculator)} 后调用一次 {@code calculate(...)}，
 * 因此台架上用 PrototypeShooter 标出来的参数可以原样搬到这里，两份代码不会漂移。
 *
 * <p><b>单位约定</b>：
 * <ul>
 *   <li>飞轮速度：{@link DcMotorEx#getVelocity()} 的默认单位 tick/s</li>
 *   <li>扳机：舵机位置 [0, 1]</li>
 *   <li>射程：英寸；仰角由机械结构固定，不在代码里表达</li>
 * </ul>
 *
 * <p><b>就绪判据</b>（{@link #update(int, boolean)} 的返回值）：目标转速非零，且
 * 「转速误差在释放误差带内」连续 {@link FlywheelParams#settleFrames} 帧
 * （{@link Params#fireSettleFrac}，比控制侧稳态带更宽松）。
 */
@Config
public class Shooter {

    // ==================== 超参数 ====================

    // ==================== 自动瞄准模型（固定仰角：只剩射程 → 转速） ====================

    /**
     * 射程 → 飞轮转速模型（大球 M1 / 小球 M2）：固定仰角下的有理形式线性回归。
     *
     * <p>标定形式（对每个发射器独立一套 A / B / C）：
     * <pre>
     *   R² / ω² = A·R + B·R² + C
     * </pre>
     * 解算形式：
     * <pre>
     *   ω(R) = R / √(A·R + B·R² + C)
     * </pre>
     * 单位：射程 R 用英寸 (in)，飞轮转速 ω 用 tick/s（{@link DcMotorEx#getVelocity()} 默认单位）。
     *
     * <p>相比旧的 {@code ω² = k·R² + n}，本式多出 {@code A·R} 项，用来吸收发射点与球门的
     * 高度差以及「转速 → 出球速度」的打滑非线性。射程先钳到 {@code [minRange, maxRange]}
     * （不做外推）。
     *
     * <p><b>A = B = C = 0 表示尚未标定</b>：分母恒为 0 ⇒ {@link #speedFor} 返回 0 ⇒
     * 目标转速为 0 ⇒ {@link #isReady()} 恒假 ⇒ 永不自动发射（安全默认）。
     */
    public static class SpeedModel {
        /** 标定射程下限 (in) */
        public double minRange = 30.0;
        /** 标定射程上限 (in) */
        public double maxRange = 85.0;
        /** 线性项系数 A (s²/in²)，对应 R² / ω² = A·R + … */
        public double a = 0.0;
        /** 二次项系数 B (s²/in³)，对应 R² / ω² = … + B·R² + … */
        public double b = 0.0;
        /** 常数项系数 C (s²/in²)，对应 R² / ω² = … + C */
        public double c = 0.0;

        /** 供 Forge / Dashboard 反射使用的空构造 */
        public SpeedModel() {
        }

        /** @return 参数是否可用于解算（有限值、区间有效，且 A/B/C 至少一项非零=已标定） */
        public boolean isValid() {
            return Double.isFinite(minRange) && Double.isFinite(maxRange)
                    && minRange < maxRange
                    && Double.isFinite(a) && Double.isFinite(b) && Double.isFinite(c)
                    && !(a == 0.0 && b == 0.0 && c == 0.0);
        }

        /** @return 射程对应的飞轮转速 (tick/s，未按 speedMax 钳制)；射程钳到标定区间 */
        public int speedFor(double range) {
            if (!isValid()) {
                return 0;
            }
            double r = clampRange(range);
            double denom = a * r + b * r * r + c;
            if (!(denom > 0.0) || !Double.isFinite(denom)) {
                return 0;       // 含 NaN / 非正 / 溢出：视为无有效转速
            }
            double speed = r / Math.sqrt(denom);
            if (!Double.isFinite(speed) || !(speed > 0.0)) {
                return 0;
            }
            return (int) Math.round(speed);
        }

        /**
         * 三点以上最小二乘拟合（供标定程序调用）。
         *
         * <p>把 {@code y = R² / ω²} 视为 {@code y = A·x + B·x² + C}（{@code x = R}），
         * 用对称 3×3 法方程 + 部分选主元高斯消元求解：
         * <pre>
         *   [ ΣR²  ΣR³  ΣR  ] [A]   [ Σ(y·R)  ]
         *   [ ΣR³  ΣR⁴  ΣR² ] [B] = [ Σ(y·R²) ]
         *   [ ΣR   ΣR²  ΣR  ] [C]   [ Σy      ]
         * </pre>
         * 拟合成功时把 {@code minRange / maxRange} 设为样本的最小 / 最大射程。
         *
         * @param ranges 标定射程 (in)，与 {@code speeds} 一一对应
         * @param speeds 实测稳态飞轮转速 (tick/s)
         * @return 已填好 A/B/C 与射程区间的新模型；点数不足 3、样本非法、矩阵奇异或结果非有限时返回 {@code null}
         */
        public static SpeedModel fit(double[] ranges, double[] speeds) {
            if (ranges == null || speeds == null) {
                return null;
            }
            int n = ranges.length;
            if (n < 3 || speeds.length != n) {
                return null;
            }
            double minR = Double.POSITIVE_INFINITY;
            double maxR = Double.NEGATIVE_INFINITY;
            // 法方程左端（对称）与右端
            double s1 = 0, s2 = 0, s3 = 0, s4 = 0;      // ΣR, ΣR², ΣR³, ΣR⁴
            double t0 = 0, t1 = 0, t2 = 0;              // Σy, Σ(y·R), Σ(y·R²)
            for (int i = 0; i < n; i++) {
                double r = ranges[i];
                double w = speeds[i];
                if (!Double.isFinite(r) || !Double.isFinite(w) || !(r > 0.0) || !(w > 0.0)) {
                    return null;
                }
                double y = r * r / (w * w);
                if (!Double.isFinite(y)) {
                    return null;
                }
                double r2 = r * r;
                s1 += r;
                s2 += r2;
                s3 += r2 * r;
                s4 += r2 * r2;
                t0 += y;
                t1 += y * r;
                t2 += y * r2;
                minR = Math.min(minR, r);
                maxR = Math.max(maxR, r);
            }
            if (!(maxR > minR)) {
                return null;        // 所有样本同距离：无法定出 3 个系数
            }
            double[][] m = {
                    {s2, s3, s1, t1},
                    {s3, s4, s2, t2},
                    {s1, s2, (double) n, t0},
            };
            double[] abc = solve3(m);
            if (abc == null) {
                return null;
            }
            SpeedModel model = new SpeedModel();
            model.a = abc[0];
            model.b = abc[1];
            model.c = abc[2];
            model.minRange = minR;
            model.maxRange = maxR;
            return model.isValid() ? model : null;
        }

        /**
         * 求解 3×3 线性方程组 {@code m · x = rhs}（{@code m} 为增广矩阵，第 4 列是右端项）。
         *
         * @param m 3 行 4 列增广矩阵（内部会被就地消元）
         * @return 解向量；矩阵奇异或解非有限时返回 {@code null}
         */
        private static double[] solve3(double[][] m) {
            for (int col = 0; col < 3; col++) {
                // 部分选主元：取该列绝对值最大的行
                int pivot = col;
                for (int row = col + 1; row < 3; row++) {
                    if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) {
                        pivot = row;
                    }
                }
                if (!(Math.abs(m[pivot][col]) > 1e-12)) {
                    return null;
                }
                double[] tmp = m[col];
                m[col] = m[pivot];
                m[pivot] = tmp;
                // 消元
                for (int row = col + 1; row < 3; row++) {
                    double factor = m[row][col] / m[col][col];
                    for (int k = col; k < 4; k++) {
                        m[row][k] -= factor * m[col][k];
                    }
                }
            }
            // 回代
            double[] x = new double[3];
            for (int row = 2; row >= 0; row--) {
                double sum = m[row][3];
                for (int k = row + 1; k < 3; k++) {
                    sum -= m[row][k] * x[k];
                }
                if (!(Math.abs(m[row][row]) > 1e-12)) {
                    return null;
                }
                x[row] = sum / m[row][row];
            }
            for (double v : x) {
                if (!Double.isFinite(v)) {
                    return null;
                }
            }
            return x;
        }

        private double clampRange(double range) {
            if (!(range > minRange)) {
                return minRange;        // 含 NaN：退化为区间下限
            }
            return Math.min(range, maxRange);
        }
    }

    /** 自动瞄准的单发射器解算结果 */
    public static class ShotSolution {
        /** 所需平转角（rad，0 = 车头，逆时针为正） */
        public final double yaw;
        /** 射程（英寸） */
        public final double range;
        /** 对应飞轮转速 (tick/s，已按 speedMax 钳制) */
        public final int speed;
        /**
         * 请求射程是否落在有效区间 {@code [minRange, maxRange]} 内。
         * false 表示射程已被钳到端点：转速只是端点近似，不应自动发射。
         */
        public final boolean rangeValid;

        public ShotSolution(double yaw, double range, int speed, boolean rangeValid) {
            this.yaw = yaw;
            this.range = range;
            this.speed = speed;
            this.rangeValid = rangeValid;
        }
    }

    /**
     * 单个发射器的超参数。大球与小球各持一份实例，故各字段为实例字段。
     */
    public static class Params {
        /**
         * 飞轮速度环的完整参数集（前馈 / PI / 两个滤波器 / 电压归一化 / 量化判据）。
         * 大球传 {@link FlywheelParams#BIG}，小球传 {@link FlywheelParams#SMALL}；
         * <b>所有飞轮控制数值只在 {@link FlywheelParams} 里维护，本类不重复定义</b>。
         */
        public FlywheelParams flywheel = FlywheelParams.copyOf(FlywheelParams.BIG);

        // ---- 自动瞄准：预载与连续模型 ----

        /** 该发射器预载最大飞轮转速 (tick/s)；预载解算超过该值时改用该值 */
        public int preSpeedMax = 2000;

        /**
         * 转速目标死区 (tick/s)：新解算值与当前目标之差小于该值时不改变目标。
         *
         * <p>自动瞄准下射程由位姿每帧重算（{@code ω = R / √(A·R + B·R² + C)}），
         * 位姿噪声会让目标转速逐帧跳动；而 {@link FlywheelCalculator} 只要目标变化 1 tick/s
         * 就会把稳态计数清零，导致 {@link #isReady()} 永远不成立、扳机永不释放。
         * 取一个量化台阶（约 20 tick/s，对应射程约 3.6 in）作为死区即可消除该抖动。
         */
        public int speedDeadband = 20;

        /** 射程 → 飞轮转速（R²/ω² 线性回归），大球与小球各一套 A/B/C */
        public SpeedModel speedModel = new SpeedModel();

        // ---- 扳机 ----
        /** 扳机释放（发射）时的舵机位置 */
        public double triggerOnPos = 1.0;
        /** 扳机关闭时的舵机位置 */
        public double triggerOffPos = 0.0;

        // ---- 就绪判据 ----
        /**
         * 释放扳机的转速到位误差带比例（放宽版）。
         *
         * <p>控制侧的到位判据用 {@link FlywheelParams#settleFrac}（0.02），但那个误差带同时
         * 是<b>积分门限、电压冻结窗口、速度滤波拐点</b>的基准，放宽它会连带改变控制律。
         * 这里单独开一个只影响「是否允许释放扳机」的误差带比例：
         * {@code fireBand = max(fireSettleFrac·|ω*|, 2·quantStep)}，连续
         * {@link FlywheelParams#settleFrames} 帧落在带内即认为转速到位。
         *
         * <p>默认 0.05（±5%），比控制侧 0.02 更宽松，用于应对发射瞬间飞轮掉速导致的
         * 「迟迟不判到位、扳机不放」问题。设回 0.02 即退回与控制侧同带。
         */
        public double fireSettleFrac = 0.05;

        /**
         * 是否启用<b>飞轮掉速应对模式</b>（{@link FlywheelDropParams}）。
         *
         * <p>现行默认（第五代：小飞轮独立）：<b>仅小球为 {@code true}</b>，并默认启用
         * {@code FlywheelDropParams.mode=MODE2_LOCK_DUTY}。大球保持 {@code false}：每帧被强制写回
         * {@link FlywheelCalculator.DropMode#MODE1_ORIGINAL}，控制算法与改动前逐位一致。
         * 这是一个实例开关而不是 Dashboard 字段：大球绝不允许被误切到实验模式。
         * 自适应 PI 暂不启用。
         */
        public boolean dropModesEnabled = false;

        /** 供 Forge / Dashboard 反射使用的空构造 */
        public Params() {
        }

        /**
         * @param flywheel 该发射器的飞轮参数集
         */
        public Params(FlywheelParams flywheel) {
            this.flywheel = flywheel;
        }
    }

    /** 大球发射器超参数：飞轮参数指向 {@link FlywheelParams#BIG} */
    public static Params BIG_PARAMS = new Params(FlywheelParams.BIG);

    /** 小球发射器超参数：飞轮参数指向 {@link FlywheelParams#SMALL} */
    public static Params SMALL_PARAMS = new Params(FlywheelParams.SMALL);

    static {
        // 实机标定参数。固定仰角结构下只剩 2 个模型，大球 M1 / 小球 M2，参数互不共享：
        //       M1/M2: R²/ω² = A·R + B·R² + C（固定仰角下的射程→转速回归）
        //       未标定（A=B=C=0）时 solve 安全回退（转速 0，即不自动发射）。
        // 有效射程（区间外取端点、不外推）与预载转速上限，按发射器分别设置
        BIG_PARAMS.speedModel.minRange = 40.0;
        BIG_PARAMS.speedModel.maxRange = 80.0;
        BIG_PARAMS.preSpeedMax = 1700;

        SMALL_PARAMS.speedModel.minRange = 40.0;
        SMALL_PARAMS.speedModel.maxRange = 70.0;
        SMALL_PARAMS.preSpeedMax = 1850;

        // T O D O 标定后填：用 OpModes/Tuning/SpeedModelCalibrationTuner 打 3~5 个距离点后
        // 拟合，把打印出的 A/B/C 粘贴到这里（同时更新上面的 minRange/maxRange）。
        BIG_PARAMS.speedModel.a = 0.0;
        BIG_PARAMS.speedModel.b = 0.0;
        BIG_PARAMS.speedModel.c = 0.0;

        SMALL_PARAMS.speedModel.a = 0.0;
        SMALL_PARAMS.speedModel.b = 0.0;
        SMALL_PARAMS.speedModel.c = 0.0;

        // 大球扳机位置：关闭 0.43 / 释放 0.2
        BIG_PARAMS.triggerOffPos = 0.43;
        BIG_PARAMS.triggerOnPos = 0.2;
        // 小球扳机位置：关闭 0.5 / 释放 0.3
        SMALL_PARAMS.triggerOffPos = 0.5;
        SMALL_PARAMS.triggerOnPos = 0.3;
        // 第五代默认（小飞轮独立）：小飞轮启用掉速应对模式（默认模式二）；大球固定第 4 代（模式一）
        SMALL_PARAMS.dropModesEnabled = true;
    }

    // ==================== 是否展开诊断遥测 ====================

    /** 是否在 6 行常规遥测之后展开飞轮控制量分解（整定/复盘时勾开） */
    public static boolean telemetryDetailed = false;

    // ==================== 运行时状态 ====================

    public final DcMotorEx motor;
    public final Servo triggerServo;

    private final Params params;
    private final Telemetry telemetry;
    /** 飞轮电机设备名，同时用作遥测条目的前缀（大球/小球两个实例的 caption 必须可区分） */
    private final String name;
    /** 母线电压传感器（取全部正读数中的最小值） */
    private final Iterable<VoltageSensor> voltageSensors;
    /** 飞轮速度环计算器（与大球/小球各一份，避免状态串台） */
    private final FlywheelCalculator calculator = new FlywheelCalculator();

    /** 最近一次下发的目标转速 (tick/s，钳制后) */
    private int targetSpeed = 0;
    /** 最近一次下发的扳机状态：true = 打开（放球进飞轮） */
    private boolean triggerOpen = false;

    /** 释放扳机判据的连续达标帧数（误差带用 {@link Params#fireSettleFrac}，帧数沿用飞轮 settleFrames） */
    private int fireSettleCount = 0;

    /** 最近一次下发的占空比（供遥测） */
    private double power = 0;

    /** 最近一次 update() 采到的飞轮转速 (tick/s)，供读取与遥测复用 */
    private double cachedVelocity = 0;
    /** 最近一次 update() 采到的电机电流 (A)，供读取与遥测复用 */
    private double cachedCurrent = 0;
    /** 最近一次 update() 采到的母线电压 (V)，无有效读数时为 NaN */
    private double cachedBusVoltage = Double.NaN;

    /**
     * @param hardwareMap      硬件映射
     * @param telemetry        遥测
     * @param motorName        飞轮电机设备名
     * @param triggerServoName 扳机舵机设备名
     * @param params           该发射器的超参数（大球传 {@link #BIG_PARAMS}，小球传 {@link #SMALL_PARAMS}）
     */
    public Shooter(HardwareMap hardwareMap, Telemetry telemetry, String motorName,
                   String triggerServoName, Params params) {
        this.telemetry = telemetry;
        this.params = (params != null) ? params : BIG_PARAMS;
        this.name = motorName;
        this.motor = hardwareMap.get(DcMotorEx.class, motorName);
        this.triggerServo = hardwareMap.get(Servo.class, triggerServoName);
        this.voltageSensors = hardwareMap.voltageSensor;

        FlywheelParams fw = this.params.flywheel;
        motor.setDirection((fw != null && fw.motorReversed)
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        // 软件速度闭环：关闭固件速度环，让 setPower 直接控制功率
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // 飞轮惯性大，停转后让其自然滑行
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        if (fw != null) {
            fw.applyTo(calculator);
        }
        calculator.reset();
    }

    /**
     * 每帧调用一次（不含扳机）：把目标转速钳制到可用范围后对飞轮执行速度闭环。
     *
     * <p>与 {@link #update(int, boolean)} 的唯一区别是不触碰扳机。自动瞄准需要
     * 「先拿到本帧就绪结果、再决定是否扣扳机」，拆成两步后自动路径每帧只写一次扳机，
     * 而不是前一帧的"先关后开"两次写。
     *
     * @param speed 目标飞轮转速 (tick/s)，钳制到 [0, {@link FlywheelParams#speedMax}]；
     *              与当前目标之差小于 {@link Params#speedDeadband} 时保持原目标不变
     * @return 飞轮转速是否到位（即当前是否具备发射条件；固定仰角结构下无俯仰机构）
     */
    public boolean updateMechanisms(int speed) {
        FlywheelParams fw = fw();

        // 钳制到可用范围
        int requestedSpeed = Math.max(0, Math.min(fw.speedMax, speed));
        // 死区：小改动不刷新目标，避免稳态判据被位姿噪声反复清零
        if (requestedSpeed == 0 || targetSpeed == 0
                || Math.abs(requestedSpeed - targetSpeed) >= params.speedDeadband) {
            targetSpeed = requestedSpeed;
        }

        // 飞轮速度闭环：参数每帧同步，Dashboard 改动即时生效
        fw.applyTo(calculator);
        // 第五代默认（小飞轮独立）：只有小飞轮会把 Dashboard 上的模式与参数灌进来（默认模式二）；
        // 大飞轮每帧被钉回第 4 代模式一，控制算法与改动前逐位一致（大飞轮不变）。
        if (params.dropModesEnabled) {
            FlywheelDropParams.applyTo(calculator);
        } else {
            calculator.mode = FlywheelCalculator.DropMode.MODE1_ORIGINAL;
        }
        // 本帧唯一的硬件采样点：转速 / 电流 / 母线电压全部缓存，getter 与遥测只读缓存
        cachedVelocity = motor.getVelocity();
        cachedCurrent = motor.getCurrent(CurrentUnit.AMPS);
        cachedBusVoltage = scanBusVoltage();

        // 释放扳机的转速就绪判据（放宽误差带）：只用 fireSettleFrac（比控制侧 settleFrac 松），
        // 帧数沿用飞轮 settleFrames。与控制侧的积分门/电压冻结/滤波拐点解耦，不影响控制律。
        double fireBand = Math.max(params.fireSettleFrac * Math.abs(targetSpeed), 2.0 * fw.quantStep);
        if (targetSpeed > 0 && Math.abs(targetSpeed - cachedVelocity) <= fireBand) {
            if (fireSettleCount < fw.settleFrames) {
                fireSettleCount++;
            }
        } else {
            fireSettleCount = 0;
        }

        power = calculator.calculate(targetSpeed, cachedVelocity, cachedBusVoltage);
        motor.setPower(power);

        return isReady();
    }

    /**
     * 转速目标 + 扳机一次下发（手动 / 测试路径）。
     *
     * <p>等价于 {@link #updateMechanisms(int)} 后紧跟 {@link #setTrigger(boolean)}；
     * 返回的是机构就绪结果，与扳机无关。
     *
     * @param release 扳机是否释放（true = 释放/发射）
     */
    public boolean update(int speed, boolean release) {
        boolean ready = updateMechanisms(speed);
        setTrigger(release);
        return ready;
    }

    /** @return 飞轮参数；未配置时回退到大球参数（与构造时的方向推断保持同一口径） */
    private FlywheelParams fw() {
        return (params.flywheel != null) ? params.flywheel : FlywheelParams.BIG;
    }

    /**
     * 自动瞄准解算：由车辆位姿、球门位姿与发射器相对位置，解出所需平转角、射程，
     * 再按本发射器的转速模型（{@link SpeedModel}）算出飞轮转速。
     *
     * <p>计算步骤：
     * <ol>
     *   <li>发射器地面投影 {@code p_s = p + R(θ)·relPos}；</li>
     *   <li>方位角 {@code β = atan2(y_g - y_s, x_g - x_s)}，所需平转角 {@code yaw = wrap(β - θ)}；</li>
     *   <li>射程 {@code d = ||p_g - p_s||}；</li>
     *   <li>转速模型：{@code ω = d̂ / √(A·d̂ + B·d̂² + C)}，{@code d̂} 为钳到标定区间的射程。</li>
     * </ol>
     *
     * <p>本方法只负责由位姿求 yaw 与射程，模型计算统一委托 {@link #solveAtRange(double, double)}，
     * 保证与"上层直接给射程"的路径共用同一份模型实现。
     *
     * @param robotPose 车辆位姿（场坐标系，x 车头方向基准）
     * @param goalPose  球门位置（仅 x/y 有效）
     * @param relPos    发射器旋转中心地面投影在车体相对坐标系中的坐标（x 车头、y 车体左侧）
     * @return 该发射器的解算结果
     */
    public ShotSolution solve(Pose2d robotPose, Pose2d goalPose, Vector2D relPos) {
        Vector2D shooterPos = AimGeometry.shooterGroundPos(robotPose, relPos);
        double range = AimGeometry.rangeTo(shooterPos, goalPose);
        double yaw = AimGeometry.bodyYaw(robotPose, shooterPos, goalPose);
        return solveAtRange(yaw, range);
    }

    /**
     * 用给定的平转角与射程套用本发射器的转速模型。
     *
     * <p>供上层在"射程不由球门点距离决定"时（例如共同瞄准模式按炮台指向到球门前沿的
     * 距离计算射程）直接传入射程；{@link #solve} 也委托本方法，保证模型只有一份实现。
     *
     * @param yaw   所需平转角（rad，0 = 车头，逆时针为正）
     * @param range 射程（英寸，模型内部再钳到标定区间）
     * @return 解算结果；转速模型未标定时退化为转速 0（不自动发射）
     */
    public ShotSolution solveAtRange(double yaw, double range) {
        if (!params.speedModel.isValid()) {
            // 转速模型未标定：退化为转速 0，保持机构安全（不会自动发射）
            return new ShotSolution(yaw, range, 0, false);
        }
        // 射程是否落在有效区间（区间外模型钳到端点，只能预载、不能自动发射）
        boolean rangeValid = Double.isFinite(range)
                && range >= params.speedModel.minRange && range <= params.speedModel.maxRange;
        // M1/M2: 射程 → 转速
        return new ShotSolution(yaw, range,
                clampSpeed(params.speedModel.speedFor(range)), rangeValid);
    }

    /** 把转速钳制到 [0, speedMax] */
    private int clampSpeed(int speed) {
        int max = (params.flywheel != null) ? params.flywheel.speedMax : Integer.MAX_VALUE;
        return Math.max(0, Math.min(max, speed));
    }

    /**
     * 仅更新扳机状态与舵机位置，不重算速度环。
     * 供自动瞄准在「本帧解算就绪」后单独扣扳机，避免用上一帧状态提前发射。
     *
     * @param open 扳机是否打开（true = 放球进飞轮）
     */
    public void setTrigger(boolean open) {
        triggerOpen = open;
        triggerServo.setPosition(open ? params.triggerOnPos : params.triggerOffPos);
    }

    /**
     * 停止发射：飞轮目标归零、扳机复位。
     */
    public void stop() {
        targetSpeed = 0;
        triggerOpen = false;
        triggerServo.setPosition(params.triggerOffPos);
        motor.setPower(0);
        power = 0;
        fireSettleCount = 0;
        calculator.reset(cachedVelocity);
    }

    // ==================== 读取 ====================

    /**
     * @return 飞轮转速是否已到位：目标非零，且在放宽误差带
     *         {@code max(Params#fireSettleFrac·|ω*|, 2·quantStep)} 内连续
     *         {@link FlywheelParams#settleFrames} 帧。
     */
    public boolean isReady() {
        return targetSpeed > 0 && fireSettleCount >= fw().settleFrames;
    }

    /** @return 该发射器的超参数（整定程序可改 {@code params.flywheel} 的字段） */
    public Params getParams() {
        return params;
    }

    /** @return 飞轮速度环计算器 */
    public FlywheelCalculator getCalculator() {
        return calculator;
    }

    /** @return 飞轮电机设备名 */
    public String getName() {
        return name;
    }

    /** @return 最近一次 update() 采到的飞轮转速 (tick/s) */
    public double getVelocity() {
        return cachedVelocity;
    }

    /** @return 最近一次下发的目标转速 (tick/s) */
    public int getTargetSpeed() {
        return targetSpeed;
    }

    /** @return 最近一次下发的扳机状态（true = 打开） */
    public boolean isTriggerOpen() {
        return triggerOpen;
    }

    /** @return 最近一次下发的占空比 */
    public double getPower() {
        return power;
    }

    /** @return 最近一次 update() 采到的电机电流 (A) */
    public double getCurrent() {
        return cachedCurrent;
    }

    /**
     * @return 最近一次 update() 采到的母线电压 (V)；无有效读数时 NaN
     */
    public double getBusVoltage() {
        return cachedBusVoltage;
    }

    /**
     * 遍历全部电压传感器采样母线电压：取所有正读数中的最小值。
     * 只在 {@link #update()} 内调用，其他接口只读 {@link #cachedBusVoltage}。
     */
    private double scanBusVoltage() {
        // HardwareMap 未提供电压传感器（如单元测试的空实现）时视为无有效读数
        if (voltageSensors == null) {
            return Double.NaN;
        }
        double result = -1;
        for (VoltageSensor sensor : voltageSensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                result = (result < 0) ? voltage : Math.min(result, voltage);
            }
        }
        return result < 0 ? Double.NaN : result;
    }

    /**
     * 输出遥测（调用方需自行 telemetry.update()）。
     * caption 以设备名为前缀，避免大球/小球两个实例的条目互相覆盖
     * （FTC Dashboard 以 caption 为键，重名时后者覆盖前者）。
     */
    public void setTelemetry() {
        telemetry.addData(name + " speed target (tick/s)", targetSpeed);
        telemetry.addData(name + " speed current (tick/s)", "%.0f", cachedVelocity);
        telemetry.addData(name + " power", "%.4f", power);
        // 占空比分解（前馈 + PID 各项）常驻上报：Dashboard 飞轮看板要用它反算
        // duty 的组成（见 FTC_Format.md「飞轮遥测规范」）。四项之和 = 未限幅前的
        // 计算输出，power 是限幅后的实际下发值。
        telemetry.addData(name + " duty kS", "%.4f", calculator.getKSTerm());
        telemetry.addData(name + " duty FF", "%.4f", calculator.getFfTerm());
        telemetry.addData(name + " duty P", "%.4f", calculator.getPTerm());
        telemetry.addData(name + " duty I", "%.4f", calculator.getITerm());
        telemetry.addData(name + " trigger open", triggerOpen);
        telemetry.addData(name + " ready", isReady());

        if (telemetryDetailed) {
            telemetry.addLine("-- " + name + " research --");
            telemetry.addData(name + " error raw (tick/s)", "%.0f", calculator.getErrorRaw());
            telemetry.addData(name + " error filt (tick/s)", "%.0f", calculator.getErrorFiltered());
            telemetry.addData(name + " tauV (ms)", "%.1f",calculator.getTauV() * 1000.0);
            telemetry.addData(name + " eBand (tick/s)", "%.0f", calculator.getErrorBand());
            telemetry.addData(name + " settled", calculator.isSettled());
            telemetry.addData(name + " vScale", "%.3f", calculator.getVScale());
            telemetry.addData(name + " vBus filt (V)", "%.2f", calculator.getBusVoltageFiltered());
            if (calculator.isBusFastActive()) {
                telemetry.addData(name + " vBus fast (V)", "%.2f", calculator.getBusVoltageFast());
                telemetry.addData(name + " vBus for s (V)", "%.2f", calculator.getBusVoltageForScale());
            }
            // 四项分解已移到上面的常驻段（duty kS / FF / P / I），这里不再重复
            // 上报同名数据，避免 telemetry 包体积翻倍。
            telemetry.addData(name + " kp*step", "%.4f", calculator.getKpQuantization());
            telemetry.addData(name + " current (A)", "%.2f", getCurrent());

            // ---- 掉速应对模式诊断（仅启用模式的实例，如小球） ----
            if (params.dropModesEnabled) {
                telemetry.addData(name + " drop mode", calculator.mode.name());
                // 0 = 未掉速，1 = 掉速中（速度还在掉），2 = 回速中
                telemetry.addData(name + " drop state", calculator.getDropStateCode());
                telemetry.addData(name + " drop depth (tick/s)", "%.0f", calculator.getDropDepth());
                telemetry.addData(name + " drop events", calculator.getDropEventCount());
                telemetry.addData(name + " drop err raw (tick/s)", "%.0f", calculator.getDropErrorRaw());
                telemetry.addData(name + " drop armed", calculator.isDropArmed());
                switch (calculator.mode) {
                    case MODE2_LOCK_DUTY:
                        telemetry.addData(name + " lock duty active", calculator.isLockDutyActive());
                        telemetry.addData(name + " lock duty remain (ms)",
                                "%.0f", calculator.getDropLockRemainSec() * 1000.0);
                        break;
                    case MODE3_BOOST_TARGET:
                        telemetry.addData(name + " boost on", calculator.isBoostOn());
                        break;
                    case MODE4_KP_SCHEDULE:
                        // 0 = 原 kp，1 = kpAccel，2 = kpDecel
                        telemetry.addData(name + " kp stage", calculator.getKpStage());
                        telemetry.addData(name + " kp used", "%.5f", calculator.getKpUsed());
                        break;
                    default:
                        break;
                }
            }
        }
    }
}
