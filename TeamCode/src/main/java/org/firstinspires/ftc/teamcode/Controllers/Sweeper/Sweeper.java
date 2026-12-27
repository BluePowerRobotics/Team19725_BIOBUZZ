package org.firstinspires.ftc.teamcode.Controllers.Sweeper;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Processors.Sensors.BallCounter;

@Config
/**
 * 集球器（Sweeper）控制器：<b>两台电机</b> —— intake（进球）与 transfer（传球）。
 *
 * <p><b>机械分工</b>
 * <ul>
 *   <li>{@code intakeMotor}（进料辊）：把地面球卷进球道；</li>
 *   <li>{@code transferMotor}（传球辊）：把球道里的球送到炮台（发球），或反向退回（吐球）。</li>
 * </ul>
 *
 * <p><b>动作与电机对应</b>
 * <table border="1">
 *   <tr><th>动作</th><th>intake 电机</th><th>transfer 电机</th><th>说明</th></tr>
 *   <tr><td>{@link #setEat()}（吸球）</td><td>正转</td><td>周期正/反转</td><td>两台同时转，球一路被卷进球道；开启 {@link #EatTransferCycleEnabled} 时 transfer 正转 0.5 s、反转 0.1 s 循环，intake 始终正转</td></tr>
 *   <tr><td>{@link #setOutput()}（吐球）</td><td>转</td><td>转</td><td>两台同时反转，把球从球道退回地面</td></tr>
 *   <tr><td>{@link #setEatEndRetract()}（吸球结束退球）</td><td>反转</td><td>反转</td><td>吸球松开后的第一阶段（默认 0.16 s）：intake 与 transfer 同时反转，把球道里的球退回一点</td></tr>
 *   <tr><td>{@link #setEatEndRecover()}（吸球结束回正）</td><td>正转</td><td>停</td><td>吸球松开后的第二阶段（默认 0.06 s）：intake 正转把球带回球道，transfer 停转</td></tr>
 *   <tr><td>{@link #setGiveBall()}（发球）</td><td>停</td><td>转</td><td><b>只转 transfer</b>，把球推向炮台</td></tr>
 *   <tr><td>{@link #setGiveBallWithIntake()}（发射联动）</td><td>正转</td><td>正转</td><td>发射期间 intake 与 transfer <b>一起转</b>，辅助送球</td></tr>
 *   <tr><td>{@link #setStop()}（停）</td><td>停</td><td>停</td><td>两台都停</td></tr>
 * </table>
 *
 * <p><b>功率参数</b>：以上四种动作的 intake 与 transfer 功率<b>各自独立</b>，均可在 Dashboard 实时调整：
 * <ul>
 *   <li>吸球：{@link #EatIntakePower} / {@link #EatTransferPower}；吸球周期反转：{@link #EatTransferCycleEnabled} / {@link #EatTransferForwardSec} / {@link #EatTransferReverseSec} / {@link #EatTransferReversePower}</li>
 *   <li>吸球结束退球：{@link #EatEndIntakePower} / {@link #EatEndTransferPower}；结束回正：{@link #EatEndRecoverIntakePower}</li>
 *   <li>吐球：{@link #OutputIntakePower} / {@link #OutputTransferPower}</li>
 *   <li>发射送球：{@link #GiveBallIntakePower}（仅联动版）/ {@link #GiveBallTransferPower}</li>
 * </ul>
 *
 * <p><b>驱动方式</b>：恒定功率驱动。电机工作在 {@code RUN_WITHOUT_ENCODER}，每帧把目标功率直接
 * {@code setPower()} 下发，不做速度闭环（各动作的 intake / transfer 各有独立功率，可在 FTC Dashboard 实时调整）。
 * 优点：逻辑简单、无固件速度环的饱和/振荡问题，负载（球多球少）变化时转速自然下降。
 * 代价：电池电压下降时同一功率对应的转速会变慢，需按实测电压重新标定功率值。
 *
 * <p>用法约定：每帧必须先调用 {@code setEat/setGiveBall/setOutput/setStop} 之一，
 * 再调用 {@link #update()} 下发；目标功率在 {@code update()} 末尾自动归零，
 * 漏调用即停车（安全默认）。
 *
 * <p><b>球道计数方向</b>：{@link #update()} 会把本帧<b>实际下发</b>的指令折算成
 * {@link BallCounter} 的计数方向（吐球 = 出球 -1、供球 = 出球 -1、吸球 = 进球 +1、
 * 停转 = 无方向请求）并写入 {@link RobotPosition#setBallMode(int)}，不再依赖操作手按键推断。
 * 供球按出球处理：球被推向炮台、离开球道，发射过程中每颗球经过光电门都会扣减计数，
 * 从而边发射边清空计数（不再只依赖扳机下降沿的一次性清零）。
 * 由于 {@code RobotPosition.update()} 早于本帧的 {@code update()}，
 * 采样方向滞后 1 帧（20 ms），对光电门边沿判定无影响。
 *
 * <p><b>铲子联动约束</b>：左右两个升降舵机为镜像机构，运行时恒有
 * {@code posL + posR == SHOVEL_POS_SUM}（默认 1）。因此只标定左侧的
 * 「抬起 / 放下」两档（{@link #ShovelUpPosL} / {@link #ShovelDownPosL}），
 * 右侧位置由约束推导，避免两侧参数各自漂移导致机构不同步。
 */
public class Sweeper {
    /** 铲子舵机设备名：左右用 +L / +R 区分 */
    private static final String SHOVEL_SERVO_L = "shovelServoL";
    private static final String SHOVEL_SERVO_R = "shovelServoR";
    /** 进料（吸球）电机设备名 */
    private static final String INTAKE_MOTOR = "sweeperMotor";
    /** 传球（送球到炮台）电机设备名 */
    private static final String TRANSFER_MOTOR = "transferMotor";

    /** 进料（吸球）电机：把地面球卷进球道 */
    public DcMotorEx intakeMotor;
    /** 传球电机：把球道里的球送到炮台（发球）或反向退回（吐球） */
    public DcMotorEx transferMotor;
    /** 铲子升降舵机（左）：控制 intake 前方铲子在抬起 / 放下两个已知角度间切换 */
    public Servo shovelServoL;
    /** 铲子升降舵机（右）：与左侧同步动作，预设位置由约束推导 */
    public Servo shovelServoR;

    private Telemetry telemetry;

    // ---- 各动作的功率参数：intake 与 transfer 各自独立，可在 FTC Dashboard 实时调整（todo: 实机标定）----

    /** 吸球（{@link #setEat()}）时 intake 功率 [-1,1] */
    public static double EatIntakePower = 0.9;
    /** 吸球（{@link #setEat()}）时 transfer 正转功率 [-1,1] */
    public static double EatTransferPower = 0.7;

    /**
     * 吸球时 transfer 周期正/反转开关。
     * true：transfer 按 {@link #EatTransferForwardSec}（默认 0.5 s）正转、
     * {@link #EatTransferReverseSec}（默认 0.1 s）反转循环；false：transfer 持续正转。
     * 无论开关如何，intake 始终按 {@link #EatIntakePower} 正转。
     */
    public static boolean EatTransferCycleEnabled = true;
    /** 吸球周期中 transfer 正转时长 (s) */
    public static double EatTransferForwardSec = 0.45;
    /** 吸球周期中 transfer 反转时长 (s) */
    public static double EatTransferReverseSec = 0.12;
    
    /** 吸球周期中 transfer 反转时的功率 [-1,1] */
    public static double EatTransferReversePower = -0.6;

    /**
     * 吸球结束「退球」（{@link #setEatEndRetract()}）时 intake 功率 [-1,1]。
     * 与 transfer 同时反转，把球退回一点。
     */
    public static double EatEndIntakePower = 0.6;
    /** 吸球结束「退球」（{@link #setEatEndRetract()}）时 transfer 功率 [-1,1]（默认反向） */
    public static double EatEndTransferPower = -0.8;
    /**
     * 吸球结束「回正」（{@link #setEatEndRecover()}）时 intake 功率 [-1,1]。
     * 默认正转，把退球阶段带出的球带回球道，防止球被吐出。
     */
    public static double EatEndRecoverIntakePower = 0.7;

    /** 吐球（{@link #setOutput()}）时 intake 功率 [-1,1]（负值即反转） */
    public static double OutputIntakePower = -0.7;
    /** 吐球（{@link #setOutput()}）时 transfer 功率 [-1,1]（负值即反转） */
    public static double OutputTransferPower = -0.7;

    /**
     * 发射联动送球（{@link #setGiveBallWithIntake()}）时 intake 功率 [-1,1]。
     * 仅联动送球（intake 与 transfer 一起转）时生效；{@link #setGiveBall()} 仍只转 transfer。
     */
    public static double GiveBallIntakePower = 0.7;
    /** 发射送球（{@link #setGiveBall()} / {@link #setGiveBallWithIntake()}）时 transfer 功率 [-1,1] */
    public static double GiveBallTransferPower = 0.9;

    /** 球道容量（仅用于遥测显示；吸球不再按此自动停止，防超持已解除） */
    public static int BallMax = 4;

    /** 本帧 intake 目标功率 [-1,1] */
    private double targetIntakePower = 0;
    /** 本帧 transfer 目标功率 [-1,1] */
    private double targetTransferPower = 0;
    /** 吸球周期计时起点（System.nanoTime），仅在吃球时有效 */
    private long eatCycleStartNanos = 0;
    /** 吸球周期是否已启动（离开吸球命令时复位） */
    private boolean eatCycleActive = false;
    /** 上一帧实际下发的 intake 功率，供遥测与计数方向判定 */
    private double lastIntakePower = 0;
    /** 上一帧实际下发的 transfer 功率，供遥测与计数方向判定 */
    private double lastTransferPower = 0;
    /** transfer 是否处于连续反转状态（按实际下发功率判定） */
    private boolean transferReversing = false;
    /** transfer 本轮连续反转的起始时刻（System.nanoTime） */
    private long transferReverseStartNanos = 0;

    /** 本帧目标是否为"吸球"（用于球道计数方向判定） */
    private boolean eatCommand = false;
    /** 本帧目标是否为"供球"（向炮台送球，计数方向按出球处理） */
    private boolean giveCommand = false;
    /** 本帧目标是否为"吐球"（把球退回地面，计数方向按出球处理） */
    private boolean outputCommand = false;

    /** 最近一次 update() 采到的 intake 功率，供读取与遥测复用 */
    private double cachedIntakePower = 0;
    /** 最近一次 update() 采到的 intake 转速 (tick/s) */
    private double cachedIntakeVelocity = 0;
    /** 最近一次 update() 采到的 intake 电流 (A) */
    private double cachedIntakeCurrent = 0;
    /** 最近一次 update() 采到的 transfer 功率 */
    private double cachedTransferPower = 0;
    /** 最近一次 update() 采到的 transfer 转速 (tick/s) */
    private double cachedTransferVelocity = 0;
    /** 最近一次 update() 采到的 transfer 电流 (A) */
    private double cachedTransferCurrent = 0;
    /** 最近一次计算出的球道计数方向（{@link BallCounter} 的 MODE_*） */
    private int lastBallLaneMode = BallCounter.MODE_IDLE;

    /** intake 电机方向：0 = REVERSE，1 = FORWARD（接线反了改这里） */
    public static int ForR = 0;
    /** transfer 电机方向：0 = REVERSE，1 = FORWARD；与 intake 装向相反时改这里 */
    public static int ForRTransfer = 0;

    /** 铲子抬起时的左铲子舵机位置 [0,1]（todo: 实机标定）；右铲子由约束推导 */
    public static double ShovelUpPosL = 0.25;
    /** 铲子放下时的左铲子舵机位置 [0,1]（todo: 实机标定）；右铲子由约束推导 */
    public static double ShovelDownPosL = 0.73;

    /**
     * 左右铲子舵机位置之和的固定值：两侧为镜像机构，运行时恒有
     * {@code posL + posR == SHOVEL_POS_SUM}（即 {@code posR = 1 − posL}）。
     *
     * <p>因此只需标定左侧的「抬起 / 放下」两档，右侧由约束推导，
     * 避免两侧参数各自漂移导致机构不同步。
     */
    public static double SHOVEL_POS_SUM = 1.0;

    /**
     * 铲子舵机位置变化速率（每秒位置单位；0 = 关闭斜坡，直接跳到目标）。
     *
     * <p>FTC 位置舵机没有「设置转速」的接口，只能用<b>每帧小幅推进下发位置</b>的方式限速。
     * 抬/放行程 0.48，默认 0.8 → 约 0.6 s 走完。速率越慢，两侧位置误差越小、
     * 出力越接近，越不容易因为两侧快慢不同把铲子别住。
     */
    public static double ShovelSlewPerSec = 0.8;

    /**
     * 右铲子斜坡速率相对左铲子的倍率（微调两侧同步）。
     *
     * <p>1.0 = 两侧同速；右侧实际偏慢（负载大 / 型号不同）时调大（如 1.15），
     * 让右侧指令跑得稍靠前，用更大的位置误差换更大出力，从而跟上左侧。
     */
    public static double ShovelSlewTrimR = 1.0;

    /** 所有已构造的实例：供 {@link #tickActiveServos()} 每帧统一推进铲子斜坡 */
    private static final java.util.List<Sweeper> ACTIVE = new java.util.ArrayList<>();

    /** 当前实际下发给左右舵机的位置（斜坡过程量，非目标） */
    private double cmdShovelPosL = 0;
    private double cmdShovelPosR = 1.0;
    /** 斜坡起点（左侧位置）与起始时刻（nanoTime） */
    private double rampFromL = 0;
    private long rampStartNanos = 0;
    /** 是否正在斜坡中 */
    private boolean rampActive = false;

    /** 当前左铲子舵机目标位置（[0,1]） */
    private double targetShovelPosL = 0;
    /** 当前右铲子舵机目标位置（[0,1]）；恒等于 {@code SHOVEL_POS_SUM − targetShovelPosL} */
    private double targetShovelPosR = 0;

    public Sweeper(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);
        this.transferMotor = hardwareMap.get(DcMotorEx.class, TRANSFER_MOTOR);
        this.shovelServoL = hardwareMap.get(Servo.class, SHOVEL_SERVO_L);
        this.shovelServoR = hardwareMap.get(Servo.class, SHOVEL_SERVO_R);
        setDirection();
        // 恒定功率驱动：绕过固件速度环，setPower 直接决定电机功率
        for (DcMotorEx m : new DcMotorEx[]{intakeMotor, transferMotor}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        // 上电默认铲子抬起，只设置内部目标、不向舵机下发位置，避免 init 阶段铲子动作；
        // 首次 update() 开始后才下发舵机位置
        setShovelUp();
        // init 阶段不动作：斜坡直接停在「抬起」档
        cmdShovelPosL = targetShovelPosL;
        cmdShovelPosR = targetShovelPosR;
        rampActive = false;
        ACTIVE.add(this);
    }

    /** 下发左右铲子舵机位置（斜坡过程量，保持 {@code posL + posR = SHOVEL_POS_SUM} 的镜像关系） */
    private void applyShovelPositions() {
        shovelServoL.setPosition(cmdShovelPosL);
        shovelServoR.setPosition(cmdShovelPosR);
    }

    /**
     * 推进铲子舵机的软件斜坡（时间基准，每帧可重复调用，结果只取决于经过的时间）。
     *
     * <p>两侧按各自速率从斜坡起点向目标插值：左侧 {@link #ShovelSlewPerSec}，
     * 右侧再乘 {@link #ShovelSlewTrimR}；任一侧到位后就停在目标，两侧都到位则斜坡结束。
     * 因为舵机是位置闭环，这条斜坡真正控制的是「每帧下发的位置差」——差值越小，
     * 舵机自身走的速度越接近、出力越接近，从而避免两端快慢不一致把铲子别住。
     */
    public void tickServos() {
        if (!rampActive) {
            return;
        }
        double dt = (System.nanoTime() - rampStartNanos) / 1e9;
        double maxStepL = ShovelSlewPerSec * dt;
        double l = rampFromL + clampStep(targetShovelPosL - rampFromL, maxStepL);
        double fromR = SHOVEL_POS_SUM - rampFromL;
        double r = fromR + clampStep(targetShovelPosR - fromR, maxStepL * ShovelSlewTrimR);
        boolean doneL = Math.abs(l - targetShovelPosL) < 1e-6;
        boolean doneR = Math.abs(r - targetShovelPosR) < 1e-6;
        cmdShovelPosL = doneL ? targetShovelPosL : l;
        cmdShovelPosR = doneR ? targetShovelPosR : r;
        if (doneL && doneR) {
            rampActive = false;
        }
        shovelServoL.setPosition(cmdShovelPosL);
        shovelServoR.setPosition(cmdShovelPosR);
    }

    /** 把增量钳到 ±limit */
    private static double clampStep(double delta, double limit) {
        if (limit < 0) {
            limit = 0;
        }
        return Math.max(-limit, Math.min(limit, delta));
    }

    /**
     * 由 {@code RobotPosition.update()} 每帧调用：推进所有存活实例的铲子斜坡。
     *
     * <p>自动程序并不每帧调用 {@link #update()}，所以斜坡另挂在这里，保证
     * 「剩余时间 ÷ 速率」的插值永远按真实时间推进。硬件已释放（opmode 结束）时
     * 写舵机会抛异常，捕获后把该实例从列表剔除。
     */
    public static void tickActiveServos() {
        for (int i = ACTIVE.size() - 1; i >= 0; i--) {
            try {
                ACTIVE.get(i).tickServos();
            } catch (RuntimeException e) {
                ACTIVE.remove(i);
            }
        }
    }

    /** 设置两台电机的方向（接线反了改 {@link #ForR} / {@link #ForRTransfer}） */
    private void setDirection() {
        intakeMotor.setDirection((ForR == 0) ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        transferMotor.setDirection((ForRTransfer == 0)
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
    }

    /**
     * 吸球：intake 始终按 {@link #EatIntakePower} 正转；transfer 按 {@link #EatTransferPower} 正转。
     *
     * <p>开启 {@link #EatTransferCycleEnabled} 时，transfer 会按
     * {@link #EatTransferForwardSec} 正转、{@link #EatTransferReverseSec} 反转循环，
     * 反转功率为 {@link #EatTransferReversePower}；关闭时 transfer 持续正转。
     */
    public void setEat() {
        targetIntakePower = EatIntakePower;
        if (EatTransferCycleEnabled) {
            if (!eatCycleActive) {
                eatCycleStartNanos = System.nanoTime();
                eatCycleActive = true;
            }
            double period = EatTransferForwardSec + EatTransferReverseSec;
            if (period <= 0) {
                targetTransferPower = EatTransferPower;
            } else {
                double elapsed = (System.nanoTime() - eatCycleStartNanos) / 1e9;
                targetTransferPower = (elapsed % period < EatTransferForwardSec)
                        ? EatTransferPower : EatTransferReversePower;
            }
        } else {
            eatCycleActive = false;
            targetTransferPower = EatTransferPower;
        }
        eatCommand = true;
        giveCommand = false;
        outputCommand = false;
    }

    /** 发球（送球到炮台）：**只转 transfer**（{@link #GiveBallTransferPower}），intake 停 */
    public void setGiveBall() {
        targetIntakePower = 0;
        targetTransferPower = GiveBallTransferPower;
        eatCommand = false;
        giveCommand = true;
        outputCommand = false;
    }

    /**
     * 发射期间联动送球：intake 按 {@link #GiveBallIntakePower}、transfer 按 {@link #GiveBallTransferPower}
     * 各自正转（两者功率独立）。球道计数方向仍按发球处理（出球）。
     */
    public void setGiveBallWithIntake() {
        targetIntakePower = GiveBallIntakePower;
        targetTransferPower = GiveBallTransferPower;
        eatCommand = false;
        giveCommand = true;
        outputCommand = false;
    }

    /** 吐球：intake 与 transfer **同时**反转，各自使用 {@link #OutputIntakePower} / {@link #OutputTransferPower} */
    public void setOutput() {
        targetIntakePower = OutputIntakePower;
        targetTransferPower = OutputTransferPower;
        eatCommand = false;
        giveCommand = false;
        outputCommand = true;
    }

    /**
     * 吸球结束退球：intake 与 transfer 同时按 {@link #EatEndIntakePower} / {@link #EatEndTransferPower} 反转。
     *
     * <p>用于吸球长按结束瞬间把球退回一点（默认持续 0.16 s）；随后由调用方切换到
     * {@link #setEatEndRecover()}，把球带回球道、防止球被吐出。
     */
    public void setEatEndRetract() {
        targetIntakePower = EatEndIntakePower;
        targetTransferPower = EatEndTransferPower;
        eatCommand = false;
        giveCommand = false;
        outputCommand = false;
    }

    /**
     * 吸球结束回正：intake 按 {@link #EatEndRecoverIntakePower} 正转，transfer 停转。
     *
     * <p>接在退球阶段之后（默认持续 0.06 s），让 intake 把球带回球道、防止球被吐出；
     * 持续时长由调用方控制。
     */
    public void setEatEndRecover() {
        targetIntakePower = EatEndRecoverIntakePower;
        targetTransferPower = 0;
        eatCommand = false;
        giveCommand = false;
        outputCommand = false;
    }

    /** 停转：两台都停 */
    public void setStop() {
        targetIntakePower = 0;
        targetTransferPower = 0;
        eatCommand = false;
        giveCommand = false;
        outputCommand = false;
    }

    /**
     * 手动直通功率：两台电机同给一个功率（负值即反向）。
     * 不改变球道计数方向的显式指令（与旧版语义一致：负功率按出球处理）。
     */
    public void setTargetPower(double power) {
        setRawPowers(power, power);
    }

    /**
     * 手动直通两台电机的独立功率（负值即反向），用于分别人工驱动进料辊与传球辊。
     *
     * <p>计数方向按"实际下发的功率"判定：任一侧为负 → 出球；两侧为正 → 进球；
     * 两侧都为 0 → 空闲。因此手动驱动同样会正确地增减球道计数。
     */
    public void setRawPowers(double intakePower, double transferPower) {
        targetIntakePower = intakePower;
        targetTransferPower = transferPower;
        eatCommand = false;
        giveCommand = false;
        outputCommand = false;
    }

    /** 铲子抬起（左侧到抬起档，右侧由约束推导） */
    public void setShovelUp() {
        setShovelTarget(ShovelUpPosL);
    }

    /** 铲子放下（左侧到放下档，右侧由约束推导） */
    public void setShovelDown() {
        setShovelTarget(ShovelDownPosL);
    }

    /**
     * 设置铲子姿态：左侧取给定位置，右侧由 {@code posL + posR = SHOVEL_POS_SUM} 推导。
     *
     * <p>左侧先钳到 [0,1]，故右侧必然也落在 [0,1]（舵机合法区间），
     * 且两者之和恒为 1（浮点误差量级 1e-16）。
     */
    private void setShovelTarget(double posL) {
        double l = Math.max(0.0, Math.min(1.0, posL));
        targetShovelPosL = l;
        targetShovelPosR = SHOVEL_POS_SUM - l;
        // 启动斜坡：从当前下发位置出发，按 ShovelSlewPerSec 逐帧逼近新目标
        rampFromL = cmdShovelPosL;
        rampStartNanos = System.nanoTime();
        rampActive = ShovelSlewPerSec > 0
                && (Math.abs(targetShovelPosL - cmdShovelPosL) > 1e-6
                || Math.abs(targetShovelPosR - cmdShovelPosR) > 1e-6);
        if (!rampActive) {
            cmdShovelPosL = targetShovelPosL;
            cmdShovelPosR = targetShovelPosR;
        }
    }

    /**
     * 连续设置铲子姿态：只给左侧位置，右侧由 {@code posL + posR = SHOVEL_POS_SUM} 推导。
     *
     * <p>用于把两侧联动到某个中间姿态（两侧等高时左侧为 0.5）。
     */
    public void setShovelPosL(double posL) {
        setShovelTarget(posL);
    }

    /** @return 左铲子当前目标位置是否处于「抬起」档 */
    public boolean isShovelUp() {
        return Math.abs(targetShovelPosL - Math.max(0.0, Math.min(1.0, ShovelUpPosL))) < 1e-6;
    }

    /**
     * 若铲子尚未抬起则抬起；已抬起时<b>不改变</b>当前目标位置（幂等）。
     *
     * <p>只写舵机位置，不动吸球电机目标功率，可在任意帧安全调用。
     */
    public void raiseShovelIfNotUp() {
        if (isShovelUp()) {
            return;
        }
        setShovelUp();
        applyShovelPositions();
    }

    public void update() {
        // 恒定功率：把目标功率直接下发给两台电机
        intakeMotor.setPower(targetIntakePower);
        transferMotor.setPower(targetTransferPower);
        lastIntakePower = targetIntakePower;
        lastTransferPower = targetTransferPower;
        // 记录 transfer 连续反转的起始时刻，供吸球结束时扣减已反转时长
        if (targetTransferPower < 0) {
            if (!transferReversing) {
                transferReversing = true;
                transferReverseStartNanos = System.nanoTime();
            }
        } else {
            transferReversing = false;
        }
        // 把本帧实际下发的指令折算为球道计数方向（供下一帧 BallCounter 采样使用）
        publishBallLaneMode();
        if (!eatCommand) {
            eatCycleActive = false;   // 离开吸球命令后，下次吸球重新从正转阶段开始
        }
        targetIntakePower = 0;    // 每帧必须重新调用set函数，否则自动归零
        targetTransferPower = 0;
        eatCommand = false;
        giveCommand = false;
        outputCommand = false;
        // 舵机保持位置：每帧刷新，保证 Dashboard 上改铲子预设位置后即时生效；
        // 斜坡进行中由 tickServos() 逐帧推进下发位置
        tickServos();
        applyShovelPositions();
        // 本帧唯一的硬件采样点：功率 / 转速 / 电流全部缓存，getter 与遥测只读缓存
        cachedIntakePower = intakeMotor.getPower();
        cachedIntakeVelocity = intakeMotor.getVelocity();
        cachedIntakeCurrent = intakeMotor.getCurrent(CurrentUnit.AMPS);
        cachedTransferPower = transferMotor.getPower();
        cachedTransferVelocity = transferMotor.getVelocity();
        cachedTransferCurrent = transferMotor.getCurrent(CurrentUnit.AMPS);
    }

    /**
     * 把本帧实际下发的电机指令折算成球道计数方向并写入 RobotPosition。
     *
     * <p>判定只用"真正下发"的指令，不看操作手按键：
     * 吐球 / 供球 = {@link BallCounter#MODE_OUTPUT}（出球 -1）；
     * 吸球 = {@link BallCounter#MODE_INTAKE}（进球 +1）；
     * 停转 = {@link BallCounter#MODE_IDLE}（不改变方向，出球锁存逐帧衰减）。
     *
     * <p>吸球周期中 transfer 的短暂反转仍按吸球上报（{@link #eatCommand}），不改变计数方向。
     *
     * <p>手动直通功率（{@link #setRawPowers}）按物理含义推断：
     * 进料辊正转 = 球进球道 → 进球；传球辊单独正转 = 球推向炮台、离开球道 → 出球；
     * 任一侧反转 = 球退回 → 出球。
     *
     * <p>满球停吸时功率已归零，因此上报 IDLE 而不是 INTAKE，与实际硬件状态一致。
     * 未初始化 RobotPosition 时静默跳过（但模式仍会算出，供独立 BallCounter 使用）。
     */
    private void publishBallLaneMode() {
        int mode;
        if (outputCommand || giveCommand) {
            mode = BallCounter.MODE_OUTPUT;
        } else if (eatCommand) {
            mode = BallCounter.MODE_INTAKE;
        } else if (lastIntakePower < 0 || lastTransferPower < 0) {
            mode = BallCounter.MODE_OUTPUT;
        } else if (lastIntakePower > 0) {
            mode = BallCounter.MODE_INTAKE;
        } else if (lastTransferPower > 0) {
            mode = BallCounter.MODE_OUTPUT;
        } else {
            mode = BallCounter.MODE_IDLE;
        }
        lastBallLaneMode = mode;

        RobotPosition rp = RobotPosition.getInstanceOrNull();
        if (rp == null) {
            return;
        }
        rp.setBallMode(mode);
    }

    // ==================== 读取 ====================

    /** @return intake 电机最近一帧采到的功率 [-1,1] */
    public double getPower() {
        return cachedIntakePower;
    }

    /** @return intake 电机最近一帧采到的转速 (tick/s) */
    public double getVel() {
        return cachedIntakeVelocity;
    }

    /** @return intake 电机最近一帧采到的电流 (A) */
    public double getCurrent() {
        return cachedIntakeCurrent;
    }

    /** @return intake 电机上一帧实际下发的功率 [-1,1] */
    public double getTargetPower() {
        return lastIntakePower;
    }

    /** @return transfer 电机最近一帧采到的功率 [-1,1] */
    public double getTransferPower() {
        return cachedTransferPower;
    }

    /** @return transfer 电机最近一帧采到的转速 (tick/s) */
    public double getTransferVel() {
        return cachedTransferVelocity;
    }

    /** @return transfer 电机最近一帧采到的电流 (A) */
    public double getTransferCurrent() {
        return cachedTransferCurrent;
    }

    /** @return transfer 电机上一帧实际下发的功率 [-1,1] */
    public double getTransferTargetPower() {
        return lastTransferPower;
    }

    /**
     * @return 若 transfer 当前处于连续反转状态，返回本轮已反转的时长 (s)；否则返回 0。
     *
     * <p>用于吸球结束退球时扣减已经在反转的时间，避免反转叠加把球吐出。
     */
    public double getTransferReverseElapsedSec() {
        if (!transferReversing) {
            return 0;
        }
        return (System.nanoTime() - transferReverseStartNanos) / 1e9;
    }

    /** @return 最近一帧的球道计数方向（{@link BallCounter} 的 MODE_INTAKE / MODE_OUTPUT / MODE_IDLE） */
    public int getBallLaneMode() {
        return lastBallLaneMode;
    }

    public int getFR() {
        return ForR;
    }

    /** @return 左铲子舵机当前指令位置（[0,1]） */
    public double getShovelPosition() {
        return targetShovelPosL;
    }

    /** @return 右铲子舵机当前指令位置（[0,1]） */
    public double getShovelPositionR() {
        return targetShovelPosR;
    }

    public void setTelemetry() {
        telemetry.addData("Intake power", "%.3f", cachedIntakePower);
        telemetry.addData("Intake vel (tick/s)", "%.0f", cachedIntakeVelocity);
        telemetry.addData("Intake current (A)", "%.3f", cachedIntakeCurrent);
        telemetry.addData("Transfer power", "%.3f", cachedTransferPower);
        telemetry.addData("Transfer vel (tick/s)", "%.0f", cachedTransferVelocity);
        telemetry.addData("Transfer current (A)", "%.3f", cachedTransferCurrent);
    }
}
