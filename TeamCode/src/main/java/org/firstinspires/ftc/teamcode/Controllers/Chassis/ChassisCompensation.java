package org.firstinspires.ftc.teamcode.Controllers.Chassis;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * 手动阶段底盘补偿（纯逻辑，无硬件依赖）。
 *
 * <p>各块补偿独立开关，只在 {@link Chassis} 的手动驾驶路径调用：
 * <ul>
 *   <li><b>逐轮正反转 trim</b>：按每个轮子的指令符号缩放轮速指令
 *       （正 = 该轮沿车体前进方向滚动），补偿四个电机/轮子正反转响应不一致。</li>
 *   <li><b>低频漂移补偿</b>：学习“指令角速度为 0 仍存在”的稳态偏航率偏置，
 *       每个运动方向单独保存，输出反向角速度抵消。只在开环纯平移时学习；
 *       航向保持/松杆回正期间不学习，但仍把已学到的偏置作为前馈输出，避免两个环互相学习。
 *       不锁绝对航向，被撞后自然接受新的朝向（航向保持开启时由航向环处理）。</li>
 *   <li><b>平移航向补偿</b>：只在纯平移（无转向指令）时保持开始平移时的绝对航向，
 *       P-I-D 控制（积分吸收低频漂移偏置的残差）；司机转动右摇杆时立即让位，
 *       松开后以新航向为目标；航向误差超过 {@link #headingHoldMaxErrorDeg} 视为大扰动
 *       （碰撞/定位跳变），重新锚定当前航向而不硬拉回。</li>
 *   <li><b>松杆航向回正</b>：记录每段纯平移开始时的航向；松开摇杆后（平移指令归零、无转向指令）
 *       继续把航向拉回该目标，最多 {@link #releaseHoldTimeoutSec} 秒。即使航向保持开关关闭也生效，
 *       与平移航向保持共用 P-I-D、死区和大误差阈值；超时、偏差过大或重新推杆即退出。</li>
 *   <li><b>平移位置保持</b>：用 Pinpoint 的 x/y 位姿。纯平移时保持沿指令方向的直线
 *       （只修正垂直于指令方向的误差：前进/后退修横向，左右平移修前后）；
 *       松杆后把车体锁在松杆时的位置（最多同样 {@link #releaseHoldTimeoutSec} 秒）。
 *       有独立开关、死区、大误差重锚/放弃与输出限幅。</li>
 * </ul>
 *
 * <p><b>叠加规则</b>：平移航向保持与低频漂移补偿可以同时工作（漂移偏置作为前馈，
 * 航向保持的积分负责收掉残差；保持期间漂移不学习）；平移位置保持作用于与航向/偏航正交的
 * x/y 平移轴，与航向补偿并行。trim 与其它补偿互不影响。
 *
 * <p>角速度指令与 {@link Chassis} 传入的 omega 同一量纲；角度使用弧度，时间使用秒，
 * 位置/速度使用 Pinpoint 的英寸与英寸/秒；所有参数可通过 FTC Dashboard 的
 * {@code @Config} 实时调整。
 */
@Config
public class ChassisCompensation {

    // ==================================================================================
    //  Dashboard 开关
    // ==================================================================================

    /** 逐轮正/反转 trim 总开关 */
    public static boolean trimEnabled = true;

    /** 低频漂移补偿开关（默认开；不锁绝对航向） */
    public static boolean driftCompEnabled = true;

    /** 平移航向保持开关（默认关；开启时与低频漂移补偿叠加） */
    public static boolean headingHoldEnabled = false;

    /** 平移位置保持开关（纯平移直线保持 + 松杆位置保持；默认开） */
    public static boolean translationHoldEnabled = true;

    // ==================================================================================
    //  逐轮正反转 trim
    //  数值为相对缩放系数，建议以最慢轮为 1.0、其余 ≤ 1.0；自动钳位到 [0,1]，NaN 按 1.0。
    //  正向 = 轮速指令为正（车体前进时四轮均为正向）；反向 = 轮速指令为负。
    // ==================================================================================

    //  标定：2026-12-23 空载测试（BRAKE，duty=±1，满占空比 1.5s）。
    //  基准取全部 8 组中的最慢者：fL 正向 2770 tick/s；正反向都折算到同一基准，
    //  这样平移时混合正/反转也不会因两个方向绝对速度不同而漂移。
    //  自检数据：fL 正/反 2770/2850，fR 2920/2830，bL 2838/2971，bR 3025/2880 tick/s。

    /** 前左轮正向 trim */
    public static double trimFLForward = 1.0000;
    /** 前左轮反向 trim */
    public static double trimFLReverse = 0.9719;
    /** 前右轮正向 trim */
    public static double trimFRForward = 0.9486;
    /** 前右轮反向 trim */
    public static double trimFRReverse = 0.9788;
    /** 后左轮正向 trim */
    public static double trimBLForward = 0.9761;
    /** 后左轮反向 trim */
    public static double trimBLReverse = 0.9323;
    /** 后右轮正向 trim */
    public static double trimBRForward = 0.9157;
    /** 后右轮反向 trim */
    public static double trimBRReverse = 0.9618;

    // ==================================================================================
    //  低频漂移补偿
    // ==================================================================================

    /** 触发漂移补偿所需的最小平移指令模长（与摇杆/速度指令同单位） */
    public static double driftStartCmd = 0.08;

    /** 判定“司机主动转向”的角速度指令阈值 (rad/s)：超过则暂停学习与补偿 */
    public static double driftTurnDeadband = 0.03;

    /** 进入一个平移方向后先等待的稳定时间 (s)，避开起速瞬态 */
    public static double driftSettleSec = 0.15;

    /** 偏航率误差低通时间常数 (s)：只让低频漂移进入学习 */
    public static double driftFilterTauSec = 0.30;

    /** 偏置积分学习速率 (1/s)；越大收敛越快，过大会追噪声 */
    public static double driftAdaptRate = 0.8;

    /** 偏置/补偿输出上限（omega 指令单位，rad/s） */
    public static double driftMaxCorrection = 0.12;

    // ==================================================================================
    //  平移航向保持 + 松杆航向回正
    // ==================================================================================

    /** 触发航向保持所需的最小平移指令模长 */
    public static double headingHoldStartCmd = 0.08;

    /** 判定“司机主动转向”的角速度指令阈值 (rad/s)：超过则让位给司机 */
    public static double headingHoldTurnDeadband = 0.03;

    /** 航向误差死区 (deg)：带内不输出修正 */
    public static double headingHoldDeadbandDeg = 0.5;

    /** 大误差阈值 (deg)：超过则重新锚定当前航向（碰撞/定位跳变不硬拉回） */
    public static double headingHoldMaxErrorDeg = 20.0;

    /** 航向保持 P 增益（omega 指令 / rad） */
    public static double headingHoldKp = 0.8;

    /** 航向保持 I 增益（omega 指令 / (rad·s)）：吸收稳态航向偏差/漂移残差；0 = 关闭积分 */
    public static double headingHoldKi = 0.5;

    /** 航向保持阻尼增益（omega 指令 / (rad/s)，取自实测偏航率） */
    public static double headingHoldKd = 0.25;

    /** 航向保持输出上限（omega 指令单位，rad/s） */
    public static double headingHoldMaxOmega = 0.35;

    /** 松杆后航向保持/回正开关（默认开；航向保持关闭时也生效，回正到本段平移开始时的航向） */
    public static boolean releaseHoldEnabled = true;

    /** 松杆后航向保持/回正的最长时间 (s)；超时或偏差超过 headingHoldMaxErrorDeg 即放弃 */
    public static double releaseHoldTimeoutSec = 1.5;

    // ==================================================================================
    //  平移位置保持（Pinpoint x/y）
    // ==================================================================================

    /** 平移位置保持 P 增益（归一化速度指令 / in）；输出会再乘 powerScale */
    public static double translationHoldKp = 0.02;

    /** 平移位置保持 D 增益（归一化速度指令 / (in/s)）；阻尼用 Pinpoint 实测速度 */
    public static double translationHoldKd = 0.005;

    /** 平移位置误差死区 (in)：带内不输出修正 */
    public static double translationHoldDeadbandIn = 0.5;

    /** 平移位置大误差阈值 (in)：直线保持时超过则当前点重锚；松杆保持时超过则放弃位置保持 */
    public static double translationHoldMaxErrorIn = 12.0;

    /** 平移位置保持输出上限（归一化速度指令）；同样乘以 powerScale */
    public static double translationHoldMaxCorrection = 0.25;

    /** 进入纯平移后先等待的稳定时间 (s)，避开起速瞬态 */
    public static double translationHoldSettleSec = 0.10;

    /** 松杆后位置保持开关（默认关：实测无法在 0.5 s 内可靠回到松杆点；复用 translationHold 的增益/死区/阈值/限幅） */
    public static boolean releasePositionHoldEnabled = false;

    // ==================================================================================
    //  常量与运行状态
    // ==================================================================================

    /** 轮速 trim 数组下标：必须与 MecanumDrive 的 leftFront,leftBack,rightBack,rightFront 顺序一致 */
    public static final int WHEEL_FL = 0;
    public static final int WHEEL_BL = 1;
    public static final int WHEEL_BR = 2;
    public static final int WHEEL_FR = 3;

    private static final int WHEEL_COUNT = 4;

    private static final int PATTERN_FORWARD = 0;
    private static final int PATTERN_BACKWARD = 1;
    private static final int PATTERN_LEFT = 2;
    private static final int PATTERN_RIGHT = 3;
    private static final int PATTERN_COUNT = 4;

    private static final double DEFAULT_DT = 0.02;
    private static final double MAX_DT = 0.2;

    /** 每帧刷新：先按配置重算 trim 表，再叠加漂移/航向/位置补偿 */
    private final double[] forwardTrims = {1.0, 1.0, 1.0, 1.0};
    private final double[] reverseTrims = {1.0, 1.0, 1.0, 1.0};

    /** 各平移方向的偏航率偏置学习值（omega 指令单位），按方向分开记忆 */
    private final double[] yawBias = new double[PATTERN_COUNT];

    /** 当前平移方向模式，-1 = 非纯平移 */
    private int pattern = -1;

    /** 当前模式已稳定时间 (s) */
    private double settleTimer;
    /** 观测到的偏航率误差低通值 (rad/s) */
    private double filteredError;

    /** 本帧是否在施加漂移补偿（输出） */
    private boolean driftActive;
    /** 遥测用：本帧使用的偏置值 */
    private double appliedDriftBias;

    /** 本帧是否在保持绝对航向 */
    private boolean headingHoldActive;
    /** 保持的绝对航向 (rad) */
    private double headingTarget;
    /** 当前航向误差 (rad)，= wrapPi(target - theta) */
    private double headingError;
    /** 本帧航向保持修正量（omega 指令单位） */
    private double headingCorrection;
    /** 航向保持积分项（rad·s） */
    private double headingIntegral;

    /** 是否处于纯平移段（用于记录段起始航向/位置） */
    private boolean straightActive;
    /** 本段纯平移开始时的航向 (rad)，松杆回正目标 */
    private double straightTarget;
    /** 本段起始位置/航向与经过时间，用于平移位置保持 */
    private double segmentX;
    private double segmentY;
    private double segmentTheta;
    private double segmentTimer;
    private boolean segmentPoseValid;

    /** 是否正在松杆后保持（航向/位置会话） */
    private boolean releaseHoldActive;
    /** 松杆回正目标航向 (rad) */
    private double releaseHoldTarget;
    /** 松杆保持已持续时间 (s) */
    private double releaseHoldTimer;
    /** 松杆回正的积分项（rad·s） */
    private double releaseHeadingIntegral;
    /** 松杆后是否在做位置保持 */
    private boolean releasePosHold;
    /** 松杆位置保持目标 (in) */
    private double releasePosX;
    private double releasePosY;

    /** 本帧是否在施加平移位置保持（直线保持或松杆位置保持） */
    private boolean translationHoldActive;
    /** 遥测用：本帧平移位置误差 (in)（直线保持 = 横向误差绝对值；松杆保持 = 距目标距离） */
    private double translationErrorIn;
    /** 本帧平移修正量（机器人坐标系归一化速度指令，已乘 powerScale） */
    private double translationCorrForward;
    private double translationCorrStrafe;

    /** 遥测用：上一帧机器人坐标系指令（已乘 powerScale） */
    private double lastCommandForward;
    private double lastCommandStrafe;
    private double lastCommandOmega;

    /**
     * 刷新 trim 表。手动驾驶每帧调用一次；瞄准模式只刷 trim 不走漂移/航向/位置补偿。
     */
    public void refreshTrimTables() {
        if (!trimEnabled) {
            for (int i = 0; i < WHEEL_COUNT; i++) {
                forwardTrims[i] = 1.0;
                reverseTrims[i] = 1.0;
            }
            return;
        }
        forwardTrims[WHEEL_FL] = sanitizeTrim(trimFLForward);
        forwardTrims[WHEEL_BL] = sanitizeTrim(trimBLForward);
        forwardTrims[WHEEL_BR] = sanitizeTrim(trimBRForward);
        forwardTrims[WHEEL_FR] = sanitizeTrim(trimFRForward);

        reverseTrims[WHEEL_FL] = sanitizeTrim(trimFLReverse);
        reverseTrims[WHEEL_BL] = sanitizeTrim(trimBLReverse);
        reverseTrims[WHEEL_BR] = sanitizeTrim(trimBRReverse);
        reverseTrims[WHEEL_FR] = sanitizeTrim(trimFRReverse);
    }

    /** 正向轮速指令的 trim 表，顺序 FL, BL, BR, FR（与 MecanumDrive 字段顺序一致，只读） */
    public double[] getForwardTrims() {
        return forwardTrims;
    }

    /** 反向轮速指令的 trim 表，顺序 FL, BL, BR, FR（与 MecanumDrive 字段顺序一致，只读） */
    public double[] getReverseTrims() {
        return reverseTrims;
    }

    /**
     * 手动驾驶补偿单步（兼容旧调用：不传位姿时漂移输出/航向保持/松杆航向可用，平移位置保持关闭）。
     *
     * @param dtSec       距上一帧的时长 (s)
     * @param forwardCmd  机器人坐标系前后速度指令（正 = 前进），已乘功率系数
     * @param strafeCmd   机器人坐标系左右速度指令（正 = 向左平移），已乘功率系数
     * @param omegaCmd    司机角速度指令（rad/s，逆时针为正），已乘功率系数
     * @param powerScale  当前功率系数 [0,1]，用于同比例缩放补偿输出
     * @param thetaRad    Pinpoint 当前航向 (rad)；无效时传入 NaN 可禁用航向保持
     * @param omegaMeas   Pinpoint 实测偏航角速度 (rad/s，逆时针为正)
     * @return 叠加漂移/航向补偿后的角速度指令（rad/s）
     */
    public double update(double dtSec,
                         double forwardCmd, double strafeCmd, double omegaCmd,
                         double powerScale, double thetaRad, double omegaMeas) {
        return update(dtSec, forwardCmd, strafeCmd, omegaCmd, powerScale,
                thetaRad, omegaMeas,
                Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }

    /**
     * 手动驾驶补偿单步（完整版，带 Pinpoint 位姿用于平移位置保持）。
     *
     * @param dtSec       距上一帧的时长 (s)
     * @param forwardCmd  机器人坐标系前后速度指令（正 = 前进），已乘功率系数
     * @param strafeCmd   机器人坐标系左右速度指令（正 = 向左平移），已乘功率系数
     * @param omegaCmd    司机角速度指令（rad/s，逆时针为正），已乘功率系数
     * @param powerScale  当前功率系数 [0,1]，用于同比例缩放补偿输出
     * @param thetaRad    Pinpoint 当前航向 (rad)；无效时传入 NaN 可禁用航向/位置补偿
     * @param omegaMeas   Pinpoint 实测偏航角速度 (rad/s，逆时针为正)
     * @param xIn         Pinpoint 场地 x 坐标 (in)
     * @param yIn         Pinpoint 场地 y 坐标 (in)
     * @param vxFieldIn   Pinpoint 场坐标系 x 线速度 (in/s)
     * @param vyFieldIn   Pinpoint 场坐标系 y 线速度 (in/s)
     * @return 叠加航向补偿后的角速度指令（rad/s）；平移修正量由
     *         {@link #getTranslationCorrectionForward()} / {@link #getTranslationCorrectionStrafe()} 取
     */
    public double update(double dtSec,
                         double forwardCmd, double strafeCmd, double omegaCmd,
                         double powerScale, double thetaRad, double omegaMeas,
                         double xIn, double yIn, double vxFieldIn, double vyFieldIn) {
        refreshTrimTables();

        double dt = (Double.isFinite(dtSec) && dtSec > 0.0 && dtSec <= MAX_DT) ? dtSec : DEFAULT_DT;
        double scale = clamp(finiteOr(powerScale, 1.0), 0.0, 1.0);
        double forward = finiteOr(forwardCmd, 0.0);
        double strafe = finiteOr(strafeCmd, 0.0);
        double omegaDriver = finiteOr(omegaCmd, 0.0);
        double measured = finiteOr(omegaMeas, 0.0);
        double theta = finiteOr(thetaRad, Double.NaN);
        double x = finiteOr(xIn, Double.NaN);
        double y = finiteOr(yIn, Double.NaN);
        double vxField = finiteOr(vxFieldIn, Double.NaN);
        double vyField = finiteOr(vyFieldIn, Double.NaN);
        double moveMag = Math.hypot(forward, strafe);

        lastCommandForward = forward;
        lastCommandStrafe = strafe;
        lastCommandOmega = omegaDriver;

        // 每帧先清零平移补偿输出，下面按条件填充
        translationHoldActive = false;
        translationErrorIn = 0.0;
        translationCorrForward = 0.0;
        translationCorrStrafe = 0.0;

        // ---------------- 1) 平移段记录 + 平移航向保持 + 松杆回正 ----------------
        double headingCorr = 0.0;
        boolean holdNow = false;
        double holdErr = 0.0;

        double holdStartCmd = nonNegativeOr(headingHoldStartCmd, 0.08);
        double holdTurnDeadband = nonNegativeOr(headingHoldTurnDeadband, 0.03);
        boolean translationCommanded = moveMag > holdStartCmd;
        boolean driverTurning = Math.abs(omegaDriver) > holdTurnDeadband;
        boolean thetaValid = Double.isFinite(theta);
        boolean positionValid = thetaValid && Double.isFinite(x) && Double.isFinite(y);
        boolean velocityValid = positionValid && Double.isFinite(vxField) && Double.isFinite(vyField);
        boolean pureTranslation = translationCommanded && !driverTurning && thetaValid;

        // 每段纯平移的起始航向/位置：松杆回正/位置保持与直线保持的基准（与 headingHoldEnabled 无关）
        boolean wasStraight = straightActive;
        double wasStraightTarget = straightTarget;
        if (pureTranslation) {
            if (!straightActive) {
                straightActive = true;
                straightTarget = theta;
                segmentX = x;
                segmentY = y;
                segmentTheta = theta;
                segmentTimer = 0.0;
                segmentPoseValid = positionValid;
            } else {
                if (!segmentPoseValid && positionValid) {
                    // 定位恢复：从当前位置重新开始
                    segmentX = x;
                    segmentY = y;
                    segmentTheta = theta;
                    segmentTimer = 0.0;
                }
                segmentPoseValid = positionValid;
                segmentTimer += dt;
            }
        } else {
            straightActive = false;
            segmentPoseValid = false;
        }

        boolean headingConditions = headingHoldEnabled && pureTranslation;
        if (headingConditions) {
            if (!headingHoldActive) {
                // 进入纯平移/司机松开转向：以当前朝向为新目标
                headingHoldActive = true;
                headingTarget = theta;
                headingIntegral = 0.0;
                holdErr = 0.0;
            } else {
                holdErr = wrapPi(headingTarget - theta);
                double maxError = Math.toRadians(nonNegativeOr(headingHoldMaxErrorDeg, 20.0));
                if (Math.abs(holdErr) > maxError) {
                    // 大扰动：接受新的朝向，不硬拉回
                    headingTarget = theta;
                    straightTarget = theta;
                    headingIntegral = 0.0;
                    holdErr = 0.0;
                } else {
                    double deadband = Math.toRadians(nonNegativeOr(headingHoldDeadbandDeg, 0.5));
                    if (Math.abs(holdErr) > deadband) {
                        double kp = nonNegativeOr(headingHoldKp, 1.0);
                        double kd = nonNegativeOr(headingHoldKd, 0.05);
                        double ki = nonNegativeOr(headingHoldKi, 0.0);
                        double maxOmega = nonNegativeOr(headingHoldMaxOmega, 0.4);
                        if (ki > 0.0) {
                            double maxIntegral = maxOmega / ki;
                            headingIntegral = clamp(headingIntegral + holdErr * dt, -maxIntegral, maxIntegral);
                        }
                        double raw = kp * holdErr + ki * headingIntegral - kd * measured;
                        double limit = maxOmega * scale;
                        headingCorr = clamp(raw * scale, -limit, limit);
                    }
                }
            }
            holdNow = true;
        } else {
            // 司机主动转向 / 无平移 / 保持关闭：释放保持，目标下一帧再取
            headingHoldActive = false;
            headingTarget = 0.0;
            holdErr = 0.0;
            headingIntegral = 0.0;
        }

        // 松杆后：航向回正 + 位置保持，最多 releaseHoldTimeoutSec 秒
        boolean releaseEnabled = releaseHoldEnabled || releasePositionHoldEnabled;
        boolean releaseTrigger = wasStraight && !translationCommanded && !driverTurning && thetaValid;
        if (!releaseEnabled || !thetaValid || driverTurning || translationCommanded) {
            // 关闭 / 定位无效 / 司机转向 / 重新推杆：退出松杆保持
            releaseHoldActive = false;
            releaseHoldTimer = 0.0;
            releaseHoldTarget = 0.0;
            releaseHeadingIntegral = 0.0;
            releasePosHold = false;
        } else {
            if (!releaseHoldActive && releaseTrigger) {
                releaseHoldActive = true;
                releaseHoldTarget = wasStraightTarget;
                releaseHoldTimer = 0.0;
                releaseHeadingIntegral = 0.0;
                releasePosX = x;
                releasePosY = y;
                releasePosHold = releasePositionHoldEnabled && positionValid;
            }
            if (releaseHoldActive) {
                releaseHoldTimer += dt;
                double timeout = nonNegativeOr(releaseHoldTimeoutSec, 1.5);
                if (releaseHoldTimer > timeout) {
                    releaseHoldActive = false;
                    releasePosHold = false;
                } else {
                    // 松杆航向回正
                    double releaseErr = wrapPi(releaseHoldTarget - theta);
                    double maxError = Math.toRadians(nonNegativeOr(headingHoldMaxErrorDeg, 20.0));
                    if (releaseHoldEnabled) {
                        if (Math.abs(releaseErr) > maxError) {
                            // 松杆后被大幅推动/定位跳变：放弃回正，接受当前朝向
                            releaseHoldActive = false;
                            releasePosHold = false;
                        } else {
                            double deadband = Math.toRadians(nonNegativeOr(headingHoldDeadbandDeg, 0.5));
                            if (Math.abs(releaseErr) > deadband) {
                                double kp = nonNegativeOr(headingHoldKp, 1.0);
                                double kd = nonNegativeOr(headingHoldKd, 0.05);
                                double ki = nonNegativeOr(headingHoldKi, 0.0);
                                double maxOmega = nonNegativeOr(headingHoldMaxOmega, 0.4);
                                if (ki > 0.0) {
                                    double maxIntegral = maxOmega / ki;
                                    releaseHeadingIntegral = clamp(
                                            releaseHeadingIntegral + releaseErr * dt,
                                            -maxIntegral, maxIntegral);
                                }
                                double raw = kp * releaseErr + ki * releaseHeadingIntegral - kd * measured;
                                double limit = maxOmega * scale;
                                headingCorr = clamp(raw * scale, -limit, limit);
                            }
                            holdErr = releaseErr;
                            holdNow = true;
                        }
                    }

                    // 松杆位置保持：锁在松杆时的 x/y
                    if (releaseHoldActive && releasePosHold && releasePositionHoldEnabled && positionValid) {
                        double ex = releasePosX - x;
                        double ey = releasePosY - y;
                        double dist = Math.hypot(ex, ey);
                        double maxErrIn = nonNegativeOr(translationHoldMaxErrorIn, 12.0);
                        if (dist > maxErrIn) {
                            // 被推动/定位跳变：放弃位置保持
                            releasePosHold = false;
                        } else {
                            translationErrorIn = dist;
                            if (dist > nonNegativeOr(translationHoldDeadbandIn, 0.5)) {
                                double kp = nonNegativeOr(translationHoldKp, 0.02);
                                double kd = nonNegativeOr(translationHoldKd, 0.005);
                                double maxCorr = nonNegativeOr(translationHoldMaxCorrection, 0.25);
                                double vxF = Double.isFinite(vxField) ? vxField : 0.0;
                                double vyF = Double.isFinite(vyField) ? vyField : 0.0;
                                double cos = Math.cos(theta);
                                double sin = Math.sin(theta);
                                // 场地误差/速度 → 当前机器人坐标系
                                double bodyEx = cos * ex + sin * ey;
                                double bodyEy = -sin * ex + cos * ey;
                                double vxBody = cos * vxF + sin * vyF;
                                double vyBody = -sin * vxF + cos * vyF;
                                double rawF = kp * bodyEx - kd * vxBody;
                                double rawS = kp * bodyEy - kd * vyBody;
                                double mag = Math.hypot(rawF, rawS);
                                if (mag > maxCorr && mag > 0.0) {
                                    rawF *= maxCorr / mag;
                                    rawS *= maxCorr / mag;
                                }
                                translationCorrForward = rawF * scale;
                                translationCorrStrafe = rawS * scale;
                                translationHoldActive = true;
                                holdNow = true;
                            }
                        }
                    }
                }
            }
        }
        headingError = holdErr;
        headingCorrection = headingCorr;

        // ---------------- 2) 纯平移直线保持（平移位置保持） ----------------
        // 只修正垂直于指令方向的误差：前进/后退修横向，左右平移修前后。
        if (translationHoldEnabled && pureTranslation && segmentPoseValid && velocityValid
                && segmentTimer >= nonNegativeOr(translationHoldSettleSec, 0.10)
                && moveMag > 0.0) {
            double ux = forward / moveMag;
            double uy = strafe / moveMag;
            double dTheta = theta - segmentTheta;
            double cosD = Math.cos(dTheta);
            double sinD = Math.sin(dTheta);
            // 指令方向在本段起始坐标系中的方向（有头 / 无头均适用）
            double dirX = cosD * ux - sinD * uy;
            double dirY = sinD * ux + cosD * uy;
            double cos0 = Math.cos(segmentTheta);
            double sin0 = Math.sin(segmentTheta);
            double dx = x - segmentX;
            double dy = y - segmentY;
            // 位置在本段起始坐标系中的分量
            double px = cos0 * dx + sin0 * dy;
            double py = -sin0 * dx + cos0 * dy;
            double nx = -dirY;
            double ny = dirX;
            double e = px * nx + py * ny;
            double maxErrIn = nonNegativeOr(translationHoldMaxErrorIn, 12.0);
            translationErrorIn = Math.abs(e);
            if (Math.abs(e) > maxErrIn) {
                // 大扰动/定位跳变：当前点作为新起点重新开始，不硬拉回
                segmentX = x;
                segmentY = y;
                segmentTimer = 0.0;
            } else if (Math.abs(e) > nonNegativeOr(translationHoldDeadbandIn, 0.5)) {
                double vxS = cos0 * vxField + sin0 * vyField;
                double vyS = -sin0 * vxField + cos0 * vyField;
                double kp = nonNegativeOr(translationHoldKp, 0.02);
                double kd = nonNegativeOr(translationHoldKd, 0.005);
                double maxCorr = nonNegativeOr(translationHoldMaxCorrection, 0.25);
                double mag = -(kp * e + kd * (vxS * nx + vyS * ny));
                mag = clamp(mag, -maxCorr, maxCorr);
                double cSx = mag * nx;
                double cSy = mag * ny;
                // 起始坐标系修正 → 当前机器人坐标系
                translationCorrForward = (cosD * cSx + sinD * cSy) * scale;
                translationCorrStrafe = (-sinD * cSx + cosD * cSy) * scale;
                translationHoldActive = true;
            }
        }

        // ---------------- 3) 低频漂移补偿 ----------------
        // 逻辑：开环纯平移时学习 yaw 偏置；航向保持/松杆回正期间不学习，
        // 但仍输出已学到的偏置作为前馈（航向保持的积分负责收掉残差）。
        double driftCorr = 0.0;
        boolean driftNow = false;
        boolean driftConditions = driftCompEnabled
                && moveMag > nonNegativeOr(driftStartCmd, 0.08)
                && Math.abs(omegaDriver) <= nonNegativeOr(driftTurnDeadband, 0.03);

        if (driftConditions) {
            int nextPattern = classifyPattern(forward, strafe);
            if (nextPattern != pattern) {
                pattern = nextPattern;
                settleTimer = 0.0;
                filteredError = 0.0;
            } else {
                settleTimer += dt;
            }

            double maxBias = nonNegativeOr(driftMaxCorrection, 0.12);
            double settle = nonNegativeOr(driftSettleSec, 0.15);
            if (!holdNow && settleTimer >= settle) {
                // 纯平移时期望偏航率为 omegaDriver（通常为 0），残差即实测漂移
                double residual = measured - omegaDriver;
                double tau = nonNegativeOr(driftFilterTauSec, 0.30);
                double alpha = tau <= 0.0 ? 1.0 : Math.min(1.0, dt / (tau + dt));
                filteredError += alpha * (residual - filteredError);

                double rate = nonNegativeOr(driftAdaptRate, 0.8);
                yawBias[pattern] = clamp(yawBias[pattern] + rate * filteredError * dt, -maxBias, maxBias);
            }
            yawBias[pattern] = clamp(yawBias[pattern], -maxBias, maxBias);
            appliedDriftBias = yawBias[pattern];
            driftCorr = clamp(-appliedDriftBias * scale, -maxBias, maxBias);
            driftNow = true;
        } else {
            pattern = -1;
            settleTimer = 0.0;
            filteredError = 0.0;
            appliedDriftBias = 0.0;
        }
        driftActive = driftNow;

        // ---------------- 4) 合并输出 ----------------
        return omegaDriver + headingCorr + driftCorr;
    }

    /**
     * 清空瞬态状态（停止 / Action 占用 / 切换瞄准模式时调用）。
     * 已学到的各方向偏航偏置保留，下一次进入同一方向继续使用。
     */
    public void reset() {
        pattern = -1;
        settleTimer = 0.0;
        filteredError = 0.0;
        driftActive = false;
        appliedDriftBias = 0.0;

        headingHoldActive = false;
        headingTarget = 0.0;
        headingError = 0.0;
        headingCorrection = 0.0;
        headingIntegral = 0.0;

        straightActive = false;
        straightTarget = 0.0;
        segmentX = 0.0;
        segmentY = 0.0;
        segmentTheta = 0.0;
        segmentTimer = 0.0;
        segmentPoseValid = false;

        releaseHoldActive = false;
        releaseHoldTarget = 0.0;
        releaseHoldTimer = 0.0;
        releaseHeadingIntegral = 0.0;
        releasePosHold = false;
        releasePosX = 0.0;
        releasePosY = 0.0;

        translationHoldActive = false;
        translationErrorIn = 0.0;
        translationCorrForward = 0.0;
        translationCorrStrafe = 0.0;
        lastCommandForward = 0.0;
        lastCommandStrafe = 0.0;
        lastCommandOmega = 0.0;
    }

    /** 清空瞬态状态并清空已学到的漂移偏置（测试 / 需要重新学习时使用） */
    public void resetLearning() {
        reset();
        for (int i = 0; i < PATTERN_COUNT; i++) {
            yawBias[i] = 0.0;
        }
    }

    // ==================================================================================
    //  遥测 / 诊断
    // ==================================================================================

    public boolean isDriftActive() {
        return driftActive;
    }

    public boolean isHeadingHoldActive() {
        return headingHoldActive;
    }

    /** 本帧是否正在松杆后保持（航向或位置） */
    public boolean isReleaseHoldActive() {
        return releaseHoldActive;
    }

    /** 本帧是否正在做平移位置保持（直线保持或松杆位置保持） */
    public boolean isTranslationHoldActive() {
        return translationHoldActive;
    }

    /** 本帧是否正在做松杆位置保持 */
    public boolean isReleasePositionHoldActive() {
        return releasePosHold;
    }

    /** 当前航向误差 (rad)：target - theta，已归一化到 [-π, π] */
    public double getHeadingErrorRad() {
        return headingError;
    }

    /** 本帧航向保持修正量（omega 指令单位） */
    public double getHeadingCorrection() {
        return headingCorrection;
    }

    /** 本帧使用的漂移偏置（未乘功率系数，omega 指令单位） */
    public double getDriftBias() {
        return appliedDriftBias;
    }

    /** 当前平移方向模式：0 前、1 后、2 左、3 右、-1 非纯平移 */
    public int getPattern() {
        return pattern;
    }

    /** 本帧平移位置误差 (in)：直线保持时为横向误差绝对值；松杆位置保持时为距目标距离 */
    public double getTranslationErrorIn() {
        return translationErrorIn;
    }

    /** 本帧平移修正量（机器人坐标系归一化速度指令，已乘 powerScale） */
    public double getTranslationCorrectionForward() {
        return translationCorrForward;
    }

    /** 本帧平移修正量（机器人坐标系归一化速度指令，已乘 powerScale） */
    public double getTranslationCorrectionStrafe() {
        return translationCorrStrafe;
    }

    /** 把手动补偿的关键状态加入遥测，供现场调参判断 */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Comp trim", trimEnabled);
        telemetry.addData("Comp drift active", driftActive);
        telemetry.addData("Comp drift bias", appliedDriftBias);
        telemetry.addData("Comp hold active", headingHoldActive);
        telemetry.addData("Comp release hold", releaseHoldActive);
        telemetry.addData("Comp release pos", releasePosHold);
        telemetry.addData("Comp hold err deg", Math.toDegrees(headingError));
        telemetry.addData("Comp heading int", headingIntegral);
        telemetry.addData("Comp trans active", translationHoldActive);
        telemetry.addData("Comp trans err in", translationErrorIn);
        telemetry.addData("Comp trans corr fwd", translationCorrForward);
        telemetry.addData("Comp trans corr strafe", translationCorrStrafe);
        telemetry.addData("Comp cmd fwd", lastCommandForward);
        telemetry.addData("Comp cmd strafe", lastCommandStrafe);
        telemetry.addData("Comp cmd omega", lastCommandOmega);
    }

    // ==================================================================================
    //  内部工具
    // ==================================================================================

    private static int classifyPattern(double forward, double strafe) {
        if (Math.abs(forward) >= Math.abs(strafe)) {
            return forward >= 0.0 ? PATTERN_FORWARD : PATTERN_BACKWARD;
        }
        return strafe >= 0.0 ? PATTERN_LEFT : PATTERN_RIGHT;
    }

    private static double sanitizeTrim(double value) {
        if (!Double.isFinite(value)) {
            return 1.0;
        }
        return clamp(value, 0.0, 1.0);
    }

    private static double finiteOr(double value, double fallback) {
        return Double.isFinite(value) ? value : fallback;
    }

    private static double nonNegativeOr(double value, double fallback) {
        if (!Double.isFinite(value)) {
            return fallback;
        }
        return Math.max(0.0, value);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double wrapPi(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}
