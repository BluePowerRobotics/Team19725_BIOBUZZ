package org.firstinspires.ftc.teamcode.Processors.RobotPosition;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.FusionLocalizer.AdaptiveEKFLocalizer;
import org.firstinspires.ftc.teamcode.Processors.Sensors.BallCounter;
import org.firstinspires.ftc.teamcode.Processors.Sensors.MagnetSensor;
import org.firstinspires.ftc.teamcode.Processors.VisionLocalizer.MT1Localizer;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.utility.filter.EMA;
//负责除视觉以外的所有状态估计
@Config
public class RobotPosition {
    static MecanumDrive drive;
    HardwareMap hardwareMap;

    /** 融合定位器：Pinpoint 速度 + Limelight 视觉 + 自适应 EKF（权威位姿来源） */
    private AdaptiveEKFLocalizer fusionLocalizer;

    /** 光电门设备名（模拟输入口，与 BallCounterTestOp 保持一致） */
    private static final String BREAK_BEAM_NAME = "breakBeam";

    /** 球道计数器：统计吸球 / 出球时经过光电门的小球个数（内部持有下属 BreakBeamSensor） */
    private BallCounter ballCounter;

    /** 磁传感器设备名（数字输入口） */
    private static final String MAGNET_SENSOR_NAME = "magnetSensor";

    /**
     * 炮台绝对平转角的预设值（弧度）：磁传感器触发即认为炮台位于该绝对角度，
     * 由 YawController 读取后用于标定 x0。FTC Dashboard 可调，也可用标定程序实测后写入。
     */
    public static double magnetYaw = 0.0;

    /** 磁传感器：炮台转到磁铁标记位置时触发（内部封装数字口电平） */
    private MagnetSensor magnetSensor;

    /** 最近一帧磁传感器是否触发（由下属 MagnetSensor 上传的布尔值） */
    private boolean turretMagnetTriggered = false;

    /** 炮台绝对平转角 y（弧度）：磁传感器触发时被设为预设值 {@link #magnetYaw} */
    private double turretAbsoluteYaw = 0.0;

    /**
     * 球道计数方向，由 OpMode 每帧在 {@link #update()} 之前通过
     * {@link #setBallCounterMode(int)} 设置：吸球 +1（MODE_INTAKE）/ 送球、吐球 -1（MODE_OUTPUT）。
     * 默认吸球方向，保证未显式设置的程序也能正常累计球数。
     */
    private int ballCounterMode = BallCounter.MODE_INTAKE;

    /**
     * HIVE 状态跟踪值：MT1 有观测时更新为观测值，无观测 / 解算被拒时保持上一状态。
     * 初值取 MIDDLE（HIVE 水平），跟踪值不会为 {@link MT1Localizer.HiveState#UNKNOWN}。
     */
    private MT1Localizer.HiveState hiveState = MT1Localizer.HiveState.MIDDLE;

    /** IMU，复用 Road Runner 已初始化的实例（设备名 "imu"），仅用于 resetYaw() */
    private IMU imu;

    public Pose2d currentPose;
    public PoseVelocity2d currentVelocity2d;

    private static RobotPosition instance;

    public static RobotPosition getInstance(){
        if(instance==null){
            throw new IllegalStateException("RobotPosition not initialized, call setInstance first");
        }
        return instance;
    }

    /**
     * @return 已初始化的实例；未初始化时返回 null。
     *         供可视化等「可选」功能安全访问，避免 {@link #getInstance()} 抛异常。
     */
    public static RobotPosition getInstanceOrNull(){
        return instance;
    }
    private RobotPosition(){
    }

;
    /**
     * 按红方初始化（Limelight pipeline 0）。
     */
    public static RobotPosition RobotPositioninit(HardwareMap hardwareMap, Pose2d initpose) {
        return RobotPositioninit(hardwareMap, initpose, TeamColor.RED);
    }

    /**
     * @param hardwareMap 硬件映射
     * @param initpose    初始位姿
     * @param teamColor   队伍颜色: 红方加载 Limelight pipeline 0, 蓝方加载 pipeline 1
     */
    public static RobotPosition RobotPositioninit(HardwareMap hardwareMap, Pose2d initpose,
                                                  TeamColor teamColor) {

        instance=new RobotPosition();
        instance.hardwareMap = hardwareMap;

        instance.currentPose = initpose != null ? initpose : new Pose2d(0,0,0);

        // ---- 先创建下属对象：BallCounter（其内部再创建下属 BreakBeam，严格层级）----
        // 层级：RobotPosition → BallCounter → BreakBeamSensor。
        // 本项目光电门约定 0 = 遮挡、1 = 未遮挡，与 BreakBeamSensor 默认的
        // "低电压 = 遮挡" 判定一致（见 BreakBeamTestOp 的实机验证）。
        // 光电门未接 / 设备名配置错误时降级为 ballCounter == null，不影响定位与行驶，
        // 只是球道计数不工作（getBallCount() 返回 0），便于分模块调试。
        try {
            instance.ballCounter = new BallCounter(hardwareMap, BREAK_BEAM_NAME);
        } catch (RuntimeException e) {
            instance.ballCounter = null;
        }

        // ---- 磁传感器：炮台绝对角标定用；未接 / 设备名错误时降级为 null ----
        try {
            instance.magnetSensor = new MagnetSensor(hardwareMap, MAGNET_SENSOR_NAME);
        } catch (RuntimeException e) {
            instance.magnetSensor = null;
        }

        // ---- 先构造融合定位器：Pinpoint 速度预测 + Limelight 视觉更新 + 自适应 Q/R ----
        // 队伍颜色决定 Limelight pipeline（红 0 / 蓝 1），由 MT1Localizer 按颜色切换。
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        instance.fusionLocalizer = new AdaptiveEKFLocalizer(
                hardwareMap, limelight, "imu", instance.currentPose, false, teamColor);

        // ---- 把融合定位器注入 RoadRunner，作为 MecanumDrive 唯一的定位器 ----
        // 位姿与速度都直接来自 EKF，不再需要外部 setPose 回写；
        // 定位器每帧仅由 RobotPosition.update() 调用一次 drive.updatePoseEstimate() 推进，
        // 轨迹 / 转向 Action 内部改为复用该帧结果。
        instance.drive = new MecanumDrive(hardwareMap, instance.fusionLocalizer);
        // IMU 复用 Road Runner 已初始化的实例
        instance.imu = instance.drive.lazyImu.get();
        return instance;
    }

    /**
     * 重置机器人位姿。
     * MecanumDrive 的 localizer 就是融合定位器本身，因此一次 setPose
     * 即同时复位 EKF 状态与内部 Pinpoint 里程计。
     *
     * @param pose 目标位姿（真实位姿）
     */
    public void ResetPoseTo(Pose2d pose) {
        drive.localizer.setPose(pose);
        currentPose = pose;
    }

    /**
     * 每帧调用：先把计数方向交给下属 BallCounter，再推进融合定位器，返回当前位姿。
     *
     * <p>层级：本方法内只更新直接下属 BallCounter（其内部再更新下属 BreakBeam），
     * 每帧每个对象只更新一次。计数方向由 OpMode 通过 {@link #setBallCounterMode(int)} 事先设置。
     */
    public Pose2d update() {
        // 先更新下属：磁传感器上传本帧布尔值；触发即表示炮台位于预设绝对角
        if (magnetSensor != null) {
            turretMagnetTriggered = magnetSensor.update();
        }
        if (turretMagnetTriggered) {
            turretAbsoluteYaw = magnetYaw;
        }

        // 先更新下属：BallCounter 内部再更新其下属 BreakBeam（每帧各一次，禁止跨层更新）
        if (ballCounter != null) {
            ballCounter.update(ballCounterMode);
        }

        // 唯一推进点：每帧只调用一次，避免同一帧的视觉观测被重复计入 EKF
        // （MecanumDrive 的轨迹 / 转向 Action 内部已改为复用本帧结果）
        currentVelocity2d = drive.updatePoseEstimate();

        // HIVE 状态跟踪：MT1 成功解出倾角观测时更新，否则保持上一状态
        MT1Localizer mt1 = fusionLocalizer.getMT1();
        if (mt1.isHiveEstimated()) {
            hiveState = mt1.getHiveState();
        }

        currentPose = drive.localizer.getPose();
        return currentPose;
    }

    // ==================== 球道计数（BallCounter → BreakBeam）====================

    /**
     * 设置球道计数方向（由 OpMode 每帧在 {@link #update()} 之前调用）。
     *
     * <p>OpMode 是上级，负责把"当前球流方向"下发给下级；
     * RobotPosition 只把该方向转发给直接下属 BallCounter，不依赖 Controllers。
     *
     * @param mode {@link BallCounter#MODE_INTAKE}（吸球，+1）
     *             或 {@link BallCounter#MODE_OUTPUT}（送球入炮台 / 吐球，-1）
     */
    public void setBallCounterMode(int mode) {
        this.ballCounterMode = mode;
    }

    /** @return 当前球道计数方向（{@link BallCounter#MODE_INTAKE} / {@link BallCounter#MODE_OUTPUT}） */
    public int getBallCounterMode() {
        return ballCounterMode;
    }

    /** @return 下属球道计数器（未成功创建时为 null） */
    public BallCounter getBallCounter() {
        return ballCounter;
    }

    /** @return 球道内当前的小球个数（由下属 BallCounter 最近一帧的结果缓存） */
    public int getBallCount() {
        return ballCounter != null ? ballCounter.getCount() : 0;
    }

    /** @return 球道估计是否已空；数据来自直接下属 BallCounter */
    public boolean isBallLaneEmpty() {
        return ballCounter == null || ballCounter.isEmpty();
    }

    /** @return 最近一帧光电门是否遮挡；只读 BallCounter 上传的缓存，不重复采样 */
    public boolean isBreakBeamBlocked() {
        return ballCounter != null && ballCounter.isBlocked();
    }

    /** @return 最近一帧光电门归一化原始电压；只读缓存，不重复采样 */
    public double getBreakBeamRawVoltage() {
        return ballCounter != null ? ballCounter.getRawVoltage() : 0.0;
    }

    /** @return 最近一帧光电门归一化滤波电压；只读缓存，不重复采样 */
    public double getBreakBeamFilteredVoltage() {
        return ballCounter != null ? ballCounter.getFilteredVoltage() : 0.0;
    }

    /**
     * 清空球道计数。调用方均为 OpMode（同层，单级调用）：
     * <ul>
     *   <li>操作手手动清空（一操 Y 键）</li>
     *   <li>转发 Turret 的"发射完毕"请求</li>
     * </ul>
     * 同时把边缘检测基准重置为最近一帧的遮挡状态，因此不会产生虚假上升沿。
     */
    public void resetBallCount() {
        if (ballCounter != null) {
            ballCounter.reset();
        }
    }

    // ==================== 炮台绝对角（MagnetSensor → YawController）====================

    /** @return 最近一帧磁传感器是否触发（由直接下属 MagnetSensor 上传） */
    public boolean isTurretMagnetTriggered() {
        return turretMagnetTriggered;
    }

    /**
     * @return 炮台绝对平转角 y（弧度）。磁传感器触发时等于预设值 {@link #magnetYaw}；
     *         其余时刻保持最近一次触发时的值，由 YawController 结合相对角 x 换算。
     */
    public double getTurretAbsoluteYaw() {
        return turretAbsoluteYaw;
    }

    /** @return 是否成功创建了磁传感器（未接 / 设备名错误时为 false） */
    public boolean hasMagnetSensor() {
        return magnetSensor != null;
    }


    public Pose2d getPose2d(){        return currentPose;    }

    public double getX(){     return currentPose.position.x;    }
    public double getY(){   return currentPose.position.y;    }
    public double getTheta(){ return currentPose.heading.toDouble();    }
    /** @return 场坐标系 X 轴线速度 (英寸/秒)。输入为体坐标系速度，按 R(θ) 旋转到场坐标系。 */
    public double getVx(){
        double vxBody = currentVelocity2d.linearVel.x;
        double vyBody = currentVelocity2d.linearVel.y;
        double theta = getTheta();
        return vxBody * Math.cos(theta) - vyBody * Math.sin(theta);
    }
    /** @return 场坐标系 Y 轴线速度 (英寸/秒)。输入为体坐标系速度，按 R(θ) 旋转到场坐标系。 */
    public double getVy(){
        double vxBody = currentVelocity2d.linearVel.x;
        double vyBody = currentVelocity2d.linearVel.y;
        double theta = getTheta();
        return vxBody * Math.sin(theta) + vyBody * Math.cos(theta);
    }
    public MecanumDrive getDrive(){return drive;}
    /** @return 自适应 EKF 融合定位器（可读取 MT1 HIVE 倾角/状态观测与 Q、R 调试量） */
    public AdaptiveEKFLocalizer getFusionLocalizer(){return fusionLocalizer;}

    /**
     * @return 当前跟踪的 HIVE 状态 (MIDDLE / AUDIENCE_UP / AUDIENCE_DOWN)。
     *         在 {@link #update()} 中于 MT1 成功解出倾角观测时更新为观测值，
     *         无观测 / 解算被拒时保持上一状态，永不为 UNKNOWN。
     */
    public MT1Localizer.HiveState getHiveState(){return hiveState;}
    public double getOmega(){return currentVelocity2d.angVel;}

    // ---- IMU 功能（原 IMUSensor.java 合并于此） ----

    /**
     * 最近一帧的 IMU 的 yaw/pitch/roll 角。
     * 由 {@code AdaptiveEKFLocalizer.update()} 每帧采样一次后上传，此处不读硬件。
     */
    public YawPitchRollAngles getYawPitchRollAngles() {
        return fusionLocalizer.getImuAngles();
    }

    /**
     * 获取指定单位的 yaw（航向角），取自 {@code AdaptiveEKFLocalizer} 最近一帧的 IMU 采样。
     * @param angleUnit 角度单位
     */
    public double getYaw(AngleUnit angleUnit) {
        return fusionLocalizer.getImuAngles().getYaw(angleUnit);
    }

    /**
     * 重置 IMU yaw 为 0。
     * 注意：Road Runner 定位依赖 IMU yaw 计算航向增量，运行中调用会破坏位姿估计，仅应在初始化/标定时使用。
     */
    public void resetYaw() {
        imu.resetYaw();
    }

}